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

Ejes del piso: X = derecha del carro, Y = adelante desde el origen del BEV (eje delantero,
BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM delante del trasero), Z = arriba. Igual que CALIB_REAL_MM.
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

CAPTURES: list[dict] = []     # {floor: (N,2) mm, img: (N,2) px, d: mm, lat: mm, n}
_LAST: dict = {}              # último ajuste (para guardar)


def _bumper_ahead_of_bev_mm() -> float:
    """Defensa delantera medida desde el origen del BEV (eje delantero)."""
    front = float(getattr(C, "ROBOT_LENGTH_MM", 176.0)) - float(getattr(C, "REAR_OVERHANG_MM", 21.8))
    return front - float(getattr(C, "BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM", 100.0))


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


def _order_grid(corners: np.ndarray, cols: int, rows: int) -> np.ndarray:
    """Esquinas (rows*cols) -> rejilla (adelante i, lateral j) con i=0 la fila más cercana (abajo en la
    imagen) y j=0 la de la izquierda, sin importar cómo quedó girado el tablero."""
    g = corners.reshape(rows, cols, 2)
    a0, a1 = g[1, 0] - g[0, 0], g[0, 1] - g[0, 0]
    if abs(a1[1]) / (np.linalg.norm(a1) + 1e-9) > abs(a0[1]) / (np.linalg.norm(a0) + 1e-9):
        g = g.transpose(1, 0, 2)     # el eje 1 es el que va hacia adelante (vertical en la imagen)
    if g[-1, 0, 1] > g[0, 0, 1]:
        g = g[::-1]                  # i=0 abajo = cerca
    if g[0, -1, 0] < g[0, 0, 0]:
        g = g[:, ::-1]               # j=0 a la izquierda
    return np.ascontiguousarray(g)


def detect(img: np.ndarray, cols: int, rows: int, square_mm: float, d_mm: float, lat_mm: float) -> dict:
    """Busca el tablero en la foto y agrega la captura. d_mm: defensa -> fila de esquinas más cercana."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCornersSB(gray, (cols, rows), cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
    if not ok:
        ok, corners = cv2.findChessboardCorners(gray, (cols, rows), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    if not ok:
        return {"ok": False, "error": f"no encontré un tablero de {cols}x{rows} esquinas internas. "
                                      "Revisa que se vea completo, plano y sin reflejos."}
    g = _order_grid(corners.reshape(-1, 2).astype(np.float64), cols, rows)
    ni, nj = g.shape[:2]
    y0 = float(d_mm) + _bumper_ahead_of_bev_mm()
    floor = np.array([[float(lat_mm) + (j - (nj - 1) / 2.0) * square_mm, y0 + i * square_mm]
                      for i in range(ni) for j in range(nj)])
    cap = {"floor": floor, "img": g.reshape(-1, 2), "d": float(d_mm), "lat": float(lat_mm), "n": len(floor)}
    CAPTURES.append(cap)
    vis = img.copy()
    cv2.drawChessboardCorners(vis, (nj, ni), g.reshape(-1, 1, 2).astype(np.float32), True)
    p0 = tuple(int(v) for v in g[0, 0])
    cv2.circle(vis, p0, 7, (0, 0, 255), 2)
    cv2.putText(vis, f"cerca-izq: ({floor[0, 0]:.0f}, {floor[0, 1]:.0f}) mm", (p0[0] + 8, p0[1] - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1, cv2.LINE_AA)
    return {"ok": True, "n": len(floor), "captures": summary(), "img": _jpg(vis)}


def summary() -> list[dict]:
    return [{"d": c["d"], "lat": c["lat"], "n": c["n"],
             "fwd_mm": [round(float(c["floor"][:, 1].min())), round(float(c["floor"][:, 1].max()))]}
            for c in CAPTURES]


def clear(last_only: bool = False) -> list[dict]:
    if last_only and CAPTURES:
        CAPTURES.pop()
    elif not last_only:
        CAPTURES.clear()
    _LAST.clear()
    return summary()


def _pose(R: np.ndarray, t: np.ndarray) -> dict:
    cw = (-R.T @ t).ravel()
    zc = R.T @ np.array([0.0, 0.0, 1.0])
    xc = R.T @ np.array([1.0, 0.0, 0.0])
    return {
        "height_mm": float(cw[2]),
        "fwd_from_rear_axle_mm": float(cw[1] + float(getattr(C, "BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM", 100.0))),
        "right_mm": float(cw[0]),
        "tilt_deg": float(math.degrees(math.asin(max(-1.0, min(1.0, -zc[2]))))),
        "yaw_deg": float(math.degrees(math.atan2(zc[0], zc[1]))),
        "roll_deg": float(math.degrees(math.asin(max(-1.0, min(1.0, xc[2]))))),
    }


def fit(snap: np.ndarray | None, current_H: np.ndarray | None) -> dict:
    if not CAPTURES:
        return {"ok": False, "error": "sin capturas: pon el tablero y presiona Detectar"}
    K, sig = _lens()
    if K is None:
        return {"ok": False, "error": "sin lens_calib.npz: la pose necesita la K del lente"}
    floor = np.concatenate([c["floor"] for c in CAPTURES])
    img = np.concatenate([c["img"] for c in CAPTURES])
    obj = np.hstack([floor, np.zeros((len(floor), 1))]).astype(np.float64)
    ok, rv, tv = cv2.solvePnP(obj, img, K, None, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return {"ok": False, "error": "solvePnP no convergió"}
    rv, tv = cv2.solvePnPRefineLM(obj, img, K, None, rv, tv)
    R, _ = cv2.Rodrigues(rv)
    proj, _ = cv2.projectPoints(obj, rv, tv, K, None)
    err_px = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
    Hf = K @ np.column_stack([R[:, 0], R[:, 1], tv.ravel()])      # piso (mm) -> imagen
    H = _A() @ np.linalg.inv(Hf)
    H /= H[2, 2]
    H_inv = np.linalg.inv(H)
    err_mm = np.linalg.norm(_img_to_floor(H, img) - floor, axis=1)
    pose = _pose(R, tv)
    out = {"ok": True, "n": int(len(floor)), "captures": len(CAPTURES), "pose": pose,
           "err_px": [round(float(err_px.mean()), 2), round(float(err_px.max()), 2)],
           "err_mm": [round(float(err_mm.mean()), 1), round(float(err_mm.max()), 1)],
           "fwd_span_mm": [round(float(floor[:, 1].min())), round(float(floor[:, 1].max()))],
           "warnings": []}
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
    return (f"guardado {calib_path.name} (altura {p['height_mm']:.1f} mm, inclinación {p['tilt_deg']:.1f}°). "
            "Reinicia el servicio para aplicarlo.")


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
