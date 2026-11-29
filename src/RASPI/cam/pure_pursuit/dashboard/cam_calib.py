"""Calibración de la cámara (BEV) desde el dashboard con un tablero de ajedrez en el piso.

Antes: calibrate.py en la Pi con ventana de OpenCV y 9 clics a mano sobre cruces medidas. Aquí:
  1. Se pone el tablero plano en el piso delante del carro, centrado (o corrido `lat_mm`), y se mide
     de la DEFENSA a la fila de esquinas internas más cercana.
  2. Foto (la misma imagen enderezada que usa la visión) -> esquinas automáticas (sin clics).
  3. Se repite con el tablero a otras distancias (cerca, medio, lejos): todas las esquinas se juntan.
  4. Ajuste de la POSE de la cámara (solvePnP con la K del lente enderezado): 6 parámetros físicos
     (altura, inclinación, giro, alabeo, posición) en vez de una homografía libre de 8. Con el tablero
     solo de cerca la homografía libre extrapolaba mal lo lejano (2026-09-22: profundidad ~2x);
     la pose física extrapola bien porque el plano del piso y la K ya están fijos.
  5. Se compara con la calibración actual sobre las mismas esquinas: si erra > ~15 mm la cámara se movió.
  6. Guardar = bev_calib.npz nuevo (respaldo con fecha del anterior); el runtime lo lee al reiniciar.

Detección, pose y homografía: las de calib_bev_tablero.py (la versión por terminal), así las dos
dan lo mismo. Ejes del piso: X = derecha, Y = adelante del EJE DELANTERO (FRONT_OVERHANG_MM detrás de
la defensa), como CALIB_REAL_MM.
"""
from __future__ import annotations

import datetime as dt
import glob
import math
import os
import shutil
from pathlib import Path

import cv2
import numpy as np

from .. import config as C

CAPTURES: list[dict] = []     # {floor: (N,2) mm, img: (N,2) px, d: mm, lat: mm, n, shape, sq}
_LAST: dict = {}              # último ajuste (para guardar)
# Las capturas sobreviven a un reinicio del dashboard (se pierden al apagar la Pi: /dev/shm).
_CAPS_FILE = os.environ.get("FOX_CAM_CAPS", "/dev/shm/wro_cam_caps.json")


def _persist() -> None:
    import json
    try:
        with open(_CAPS_FILE + ".tmp", "w") as fh:
            json.dump([{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in c.items()} for c in CAPTURES], fh)
        os.replace(_CAPS_FILE + ".tmp", _CAPS_FILE)
    except OSError:
        pass


def _restore() -> None:
    import json
    try:
        with open(_CAPS_FILE) as fh:
            for c in json.load(fh):
                c["floor"], c["img"] = np.asarray(c["floor"], np.float64), np.asarray(c["img"], np.float64)
                if "shape" in c:
                    CAPTURES.append(c)
    except (OSError, ValueError):
        pass


_restore()


def _lens():
    path = os.environ.get("FOX_LENS_CALIB", str(C.LENS_CALIB_FILE))
    if path in ("", "0") or not os.path.exists(path):
        return None, ""
    d = np.load(path)
    return d["newK"].astype(np.float64), str(d["sig"])


def _A() -> np.ndarray:
    """Piso (mm) -> BEV (px)."""
    m = float(C.MM_PER_PX)
    return np.array([[1.0 / m, 0.0, C.ROBOT_BEV_X], [0.0, -1.0 / m, C.ROBOT_BEV_Y], [0.0, 0.0, 1.0]])


def _img_to_floor(H_img2bev: np.ndarray, pts: np.ndarray) -> np.ndarray:
    bev = cv2.perspectiveTransform(pts.reshape(-1, 1, 2).astype(np.float64), H_img2bev).reshape(-1, 2)
    m = float(C.MM_PER_PX)
    return np.stack([(bev[:, 0] - C.ROBOT_BEV_X) * m, (C.ROBOT_BEV_Y - bev[:, 1]) * m], axis=1)


def detect(img: np.ndarray, cols: int, rows: int, square_mm: float, d_mm: float, lat_mm: float) -> dict:
    """Busca el tablero en la foto y agrega la captura. d_mm: defensa -> fila de esquinas más cercana."""
    from .. import calib_bev_tablero as TB
    g = TB.corners_grid(img, cols, rows)
    if g is None:
        return {"ok": False, "error": f"no encontré un tablero de {cols}x{rows} esquinas internas. "
                                      "Revisa que se vea completo, plano y sin reflejos."}
    floor = TB.floor_grid(g.shape, square_mm, d_mm).reshape(-1, 2) + np.array([float(lat_mm), 0.0])
    cap = {"floor": floor, "img": g.reshape(-1, 2).astype(np.float64), "d": float(d_mm), "lat": float(lat_mm), "n": len(floor),
           "shape": [int(g.shape[0]), int(g.shape[1])], "sq": float(square_mm)}
    CAPTURES.append(cap)
    _persist()
    vis = img.copy()
    cv2.drawChessboardCorners(vis, (g.shape[1], g.shape[0]), g.reshape(-1, 1, 2).astype(np.float32), True)
    p0 = tuple(int(v) for v in g[0, 0])
    cv2.circle(vis, p0, 7, (0, 0, 255), 2)
    cv2.putText(vis, f"cerca-izq: ({floor[0, 0]:.0f}, {floor[0, 1]:.0f}) mm", (p0[0] + 8, p0[1] - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1, cv2.LINE_AA)
    return {"ok": True, "n": len(floor), "captures": summary(), "img": _jpg(vis)}


def live_frame(img: np.ndarray, cols: int, rows: int) -> bytes:
    """Cuadro en vivo con la detección RÁPIDA del tablero dibujada (verde = lo ve, rojo = no).

    Rápida = findChessboardCornersSB sin EXHAUSTIVE ni los reintentos escalados de corners_grid: si
    aquí sale verde, "Foto + detectar" lo encuentra seguro; si sale rojo, aún podría encontrarlo
    (más lento), pero conviene acomodar el tablero hasta que salga verde.
    """
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    sc = 1.0
    if gray.shape[1] > 800:
        sc = 800.0 / gray.shape[1]
        gray = cv2.resize(gray, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA)
    ok, c = cv2.findChessboardCornersSB(gray, (cols, rows), 0)
    if not ok:   # tablero muy escorzado (cerca y cámara baja): estirado en vertical
        from .. import calib_bev_tablero as TB
        c = TB.find_stretched(gray, cols, rows, 0, fys=(2, 4))
        ok = c is not None
    vis = img.copy()
    h, w = vis.shape[:2]
    if ok:
        c = (c.reshape(-1, 2) / sc).astype(np.float32)
        cv2.drawChessboardCorners(vis, (cols, rows), c.reshape(-1, 1, 2), True)
        g = c.reshape(rows, cols, 2)
        if abs(g[0, -1, 0] - g[0, 0, 0]) < abs(g[-1, 0, 0] - g[0, 0, 0]):
            g = g.transpose(1, 0, 2)
        if g[0, 0, 1] < g[-1, 0, 1]:
            g = g[::-1]
        if g[0, 0, 0] > g[0, -1, 0]:
            g = g[:, ::-1]
        cv2.polylines(vis, [g[0].astype(np.int32).reshape(-1, 1, 2)], False, (0, 0, 255), 2)   # fila cercana
        cv2.circle(vis, tuple(int(v) for v in g[0, 0]), 7, (0, 0, 255), 2)
        txt, col = f"TABLERO OK {cols}x{rows}", (0, 200, 0)
    else:
        txt, col = f"NO veo tablero {cols}x{rows}", (0, 0, 255)
    cv2.rectangle(vis, (0, 0), (w, 28), (0, 0, 0), -1)
    cv2.putText(vis, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2, cv2.LINE_AA)
    cv2.rectangle(vis, (0, 0), (w - 1, h - 1), col, 4)
    okj, buf = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 75])
    return buf.tobytes() if okj else b""


def summary() -> list[dict]:
    return [{"d": c["d"], "lat": c["lat"], "n": c["n"],
             "fwd_mm": [round(float(c["floor"][:, 1].min())), round(float(c["floor"][:, 1].max()))]}
            for c in CAPTURES]


def clear(last_only: bool = False) -> list[dict]:
    if last_only and CAPTURES:
        CAPTURES.pop()
    elif not last_only:
        CAPTURES.clear()
    _persist()
    _LAST.clear()
    return summary()


def fit(snap: np.ndarray | None, current_H: np.ndarray | None, tune: bool = True) -> dict:
    if not CAPTURES:
        return {"ok": False, "error": "sin capturas: pon el tablero y presiona Detectar"}
    K, sig = _lens()
    if K is None:
        return {"ok": False, "error": "sin lens_calib.npz: la pose necesita la K del lente"}
    from .. import calib_bev_tablero as TB
    floor = np.concatenate([c["floor"] for c in CAPTURES])
    img = np.concatenate([c["img"] for c in CAPTURES])
    try:
        err_px, rv, tv = TB.solve_pose(floor, img, K)
    except RuntimeError as e:
        return {"ok": False, "error": str(e)}
    err_px_raw = err_px
    tuned = None
    sqs = {c.get("sq", 25.0) for c in CAPTURES}
    if tune and len(sqs) == 1:
        # Ajuste fino: cada tablero se puede mover un poco de lo medido + tamaño real del cuadro.
        tuned = TB.tune_pose(CAPTURES, K, rv, tv, sqs.pop(), fit_square=False)   # cuadro vs altura: no se separan (11-29)
        rv, tv, err_px, floor = tuned["rv"], tuned["tv"], tuned["err_px"], tuned["floor"]
    pose = TB.pose_report(rv, tv)
    R, _ = cv2.Rodrigues(rv)
    Hf = K @ np.column_stack([R[:, 0], R[:, 1], tv.ravel()])      # piso (mm) -> imagen
    H, _ = TB.h_from_pose(rv, tv, K)
    H_inv = np.linalg.inv(H)
    err_mm = TB.bev_err_mm(H, img, floor)
    out = {"ok": True, "n": int(len(floor)), "captures": len(CAPTURES), "pose": pose,
           "err_px": [round(float(err_px.mean()), 2), round(float(err_px.max()), 2)],
           "err_mm": [round(float(err_mm.mean()), 1), round(float(err_mm.max()), 1)],
           "fwd_span_mm": [round(float(floor[:, 1].min())), round(float(floor[:, 1].max()))],
           "warnings": []}
    if tuned is not None:
        out["tune"] = {"square_mm": round(float(tuned["square_mm"]), 2), "per": tuned["per"],
                       "err_px_sin": [round(float(err_px_raw.mean()), 2), round(float(err_px_raw.max()), 2)]}
        big = [p for p in tuned["per"] if abs(p["dd"]) > 15 or abs(p["dlat"]) > 15 or abs(p["dang_deg"]) > 3]
        if big:
            out["warnings"].append("el ajuste movió mucho " + ", ".join(f"la captura d={p['d']:.0f}" for p in big)
                                   + ": vuelve a medirla o quítala")
        sqs_val = float(CAPTURES[0].get("sq", 25.0))
        if abs(tuned["square_mm"] / sqs_val - 1.0) > 0.02:
            out["warnings"].append(f"el cuadro mide {tuned['square_mm']:.1f} mm según el ajuste, no {sqs_val:.1f}: "
                                   "mídelo con regla (la impresora pudo escalar la hoja)")
    if current_H is not None:
        cur = np.linalg.norm(_img_to_floor(current_H, img) - floor, axis=1)
        out["current_err_mm"] = [round(float(cur.mean()), 1), round(float(cur.max()), 1)]
        # Lejos (donde se ven las latas): cuánto difieren la actual y la nueva sobre el piso.
        far = []
        for fwd in (600.0, 1000.0, 1500.0):
            for lat in (-300.0, 0.0, 300.0):
                p = Hf @ np.array([lat, fwd, 1.0])
                if p[2] <= 0:
                    continue
                q = _img_to_floor(current_H, (p[:2] / p[2]).reshape(1, 2))[0]
                far.append({"fwd": fwd, "lat": lat, "d_mm": round(float(np.hypot(q[0] - lat, q[1] - fwd)), 0)})
        out["far_vs_current"] = far
        if out["current_err_mm"][0] > 15.0:
            out["warnings"].append(f"la calibración actual erra {out['current_err_mm'][0]:.0f} mm en el tablero: "
                                   "la cámara se movió, conviene guardar la nueva")
    span = floor[:, 1].max() - floor[:, 1].min()
    if span < 300.0:
        out["warnings"].append("todas las esquinas están en un tramo corto: agrega el tablero más lejos "
                               "(p. ej. a 40 y 80 cm de la defensa) para que lo lejano no se extrapole")
    if err_px.mean() > 1.5:
        out["warnings"].append("error de reproyección alto: revisa las distancias medidas de cada captura")
    if abs(pose["roll_deg"]) > 4.0 or abs(pose["yaw_deg"]) > 6.0:
        out["warnings"].append("la cámara está muy torcida (giro/alabeo): revisa el soporte")
    _LAST.clear()
    _LAST.update(H=H, H_inv=H_inv, sig=sig, pose=pose, err_bev_px=float(err_mm.mean() / C.MM_PER_PX))
    if snap is not None:
        out["preview"] = _preview(snap, H, floor)
    return out


def _preview(snap: np.ndarray, H: np.ndarray, floor: np.ndarray) -> str:
    bev = cv2.warpPerspective(snap, H, (C.BEV_W, C.BEV_H))
    m = float(C.MM_PER_PX)
    for fwd in range(0, int(C.ROBOT_BEV_Y * m) + 1, 100):
        y = int(round(C.ROBOT_BEV_Y - fwd / m))
        cv2.line(bev, (0, y), (C.BEV_W, y), (0, 255, 255) if fwd % 500 == 0 else (90, 90, 90), 1)
        if fwd % 200 == 0:
            cv2.putText(bev, f"{fwd}", (3, y - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)
    for lat in range(-400, 401, 100):
        x = int(round(C.ROBOT_BEV_X + lat / m))
        cv2.line(bev, (x, 0), (x, C.BEV_H), (0, 255, 255) if lat == 0 else (90, 90, 90), 1)
    for X, Y in floor:
        cv2.circle(bev, (int(round(C.ROBOT_BEV_X + X / m)), int(round(C.ROBOT_BEV_Y - Y / m))), 2, (0, 0, 255), -1)
    return _jpg(bev)


def save(calib_path: Path) -> str:
    if not _LAST:
        return "primero calcula"
    calib_path = Path(calib_path)
    if calib_path.exists():
        shutil.copy2(calib_path, calib_path.with_name(calib_path.name + ".bak_" + dt.datetime.now().strftime("%m%d_%H%M%S")))
    p = _LAST["pose"]
    tmp = calib_path.with_name(calib_path.stem + ".tmp.npz")
    np.savez(str(tmp), H=_LAST["H"], H_inv=_LAST["H_inv"], reproj_err_px=_LAST["err_bev_px"],
             lens_sig=_LAST["sig"], method="tablero_dashboard",
             **{k: np.float64(v) for k, v in p.items()})
    os.replace(tmp, calib_path)
    # La altura e inclinación también las usa la regla sorpresa (alto de la lata) y la posición de la
    # cámara el mapa: van a ~/wro_calib.json, que el runtime aplica encima de config/carrera.json.
    from .. import calib_file
    d = calib_file.load()
    cfg = dict(d.get("config") or {})
    cfg.update(CAMERA_HEIGHT_MM=round(p["height_mm"], 1), CAMERA_TILT_DEG=round(p["tilt_deg"], 2),
               CAMERA_FWD_MM=round(p["fwd_from_rear_axle_mm"], 1))
    d["config"] = cfg
    d["camera_t"] = dt.datetime.now().isoformat(timespec="seconds")
    calib_file.save(d)
    return (f"guardado {calib_path.name} + cámara en {calib_file.path().name} (altura {p['height_mm']:.1f} mm, "
            f"inclinación {p['tilt_deg']:.1f}°)")


def undo(calib_path: Path) -> str:
    calib_path = Path(calib_path)
    baks = sorted(glob.glob(str(calib_path) + ".bak_*"), key=os.path.getmtime)
    if not baks:
        return "no hay respaldo"
    shutil.copy2(baks[-1], calib_path)
    os.remove(baks[-1])
    return f"restaurado {Path(baks[-1]).name}. Reinicia el servicio para aplicarlo."


def current_H(calib_path: Path) -> np.ndarray | None:
    try:
        return np.load(str(calib_path))["H"].astype(np.float64)
    except Exception:
        return None


def _jpg(img: np.ndarray) -> str:
    import base64
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return "data:image/jpeg;base64," + base64.b64encode(buf.tobytes()).decode()
