"""BEV sin clics: tablero de ajedrez en el piso + lente calibrado -> pose de la cámara -> bev_calib.npz.

El tablero va plano en el piso, enfrente del carro, con el lado de --cols esquinas de izquierda a
derecha, centrado en el eje del carro y derecho (cuadrado con el carro). --dist-mm = distancia de la
DEFENSA a la primera fila de esquinas internas (la más cercana). Varias posiciones: repetir --pos.

Desde src/RASPI/cam, con wro-runtime parado (usa la cámara):
  python -m pure_pursuit.calib_bev_tablero --pos 83 --pos 300          # mide y reporta
  python -m pure_pursuit.calib_bev_tablero --pos 83 --pos 300 --save   # además guarda bev_calib.npz
Con varias --pos pide ENTER entre una y otra (mueve el tablero).
"""

import argparse
import math
import os
import shutil
import sys
import time

import cv2
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
if os.path.dirname(_HERE) not in sys.path:
    sys.path.insert(0, os.path.dirname(_HERE))

from vision import open_camera
from . import config as C
from .bev import BEVTransformer, _lens_sig


def grab(cap, n=10):
    """Mediana de n cuadros: quita ruido del sensor sin mover nada."""
    frames = []
    for _ in range(n + 5):
        ok, f = cap.read()
        if ok:
            frames.append(f)
        time.sleep(0.03)
    return np.median(np.stack(frames[-n:]), axis=0).astype(np.uint8)


def find_stretched(gray, cols, rows, flags=0, fys=(2, 4, 3, 5, 6)):
    """findChessboardCornersSB con la imagen estirada en vertical (deshace el escorzo del tablero en el piso).
    Devuelve las esquinas (N,1,2) en coordenadas de la imagen original, o None."""
    for fy in fys:
        im = cv2.resize(gray, None, fx=1.0, fy=float(fy), interpolation=cv2.INTER_CUBIC)
        ok, c = cv2.findChessboardCornersSB(im, (cols, rows), flags)
        if ok:
            c = c.astype(np.float64).copy()
            c[..., 1] /= fy
            return c
    return None


def corners_grid(img, cols, rows):
    """Esquinas como (filas desde la más cercana, columnas de izquierda a derecha, 2)."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ok, c = cv2.findChessboardCornersSB(gray, (cols, rows), cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not ok:   # 11-29: tablero a ~20 cm con la cámara baja = filas de atrás de ~6 px; estirar SOLO en vertical lo deshace
        c = find_stretched(gray, cols, rows, cv2.CALIB_CB_EXHAUSTIVE)
        ok = c is not None
    if ok:
        g = c.reshape(rows, cols, 2)
    else:   # 11-28: con brillo/papel ondulado solo sale con la imagen x2 y CALIB_CB_LARGER (crece desde un sub-tablero)
        for sc in (1, 3, 2):
            im = gray if sc == 1 else cv2.resize(gray, None, fx=sc, fy=sc, interpolation=cv2.INTER_CUBIC)
            for sub in ((cols, rows), (5, 4), (4, 3)):
                ok, c, meta = cv2.findChessboardCornersSBWithMeta(im, sub, cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_LARGER)
                if ok and sorted(meta.shape) == sorted((cols, rows)):
                    break
            if ok and sorted(meta.shape) == sorted((cols, rows)):
                break
        else:
            return None
        g = c.reshape(meta.shape[0], meta.shape[1], 2) / float(sc)
        if g.shape[:2] != (rows, cols):
            g = g.transpose(1, 0, 2)
    if abs(g[0, -1, 0] - g[0, 0, 0]) < abs(g[-1, 0, 0] - g[0, 0, 0]):   # el lado largo quedó vertical
        g = g.transpose(1, 0, 2)
    if g[0, 0, 1] < g[-1, 0, 1]:      # fila 0 debe ser la más cercana (abajo en la imagen)
        g = g[::-1]
    if g[0, 0, 0] > g[0, -1, 0]:      # columna 0 a la izquierda
        g = g[:, ::-1]
    return g


def floor_grid(shape, square, dist_mm):
    """mm en el marco de CALIB_REAL_MM: x derecha, y adelante del EJE DELANTERO."""
    r, c = shape[:2]
    y0 = C.FRONT_OVERHANG_MM + dist_mm
    jj, ii = np.meshgrid(np.arange(c), np.arange(r))
    return np.stack([(jj - (c - 1) / 2.0) * square, y0 + ii * square], axis=-1)


def solve_pose(obj, img, K):
    obj3 = np.column_stack([obj, np.zeros(len(obj))]).astype(np.float64)
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj3, img.astype(np.float64), K, None, flags=cv2.SOLVEPNP_IPPE)
    best = None
    for i in range(n):
        R, _ = cv2.Rodrigues(rvecs[i])
        center = (-R.T @ tvecs[i]).reshape(3)
        if center[2] <= 0:
            continue
        rv, tv = cv2.solvePnPRefineLM(obj3, img.astype(np.float64), K, None, rvecs[i].copy(), tvecs[i].copy())
        proj, _ = cv2.projectPoints(obj3, rv, tv, K, None)
        err = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
        if best is None or err.mean() < best[0].mean():
            best = (err, rv, tv)
    if best is None:
        raise RuntimeError("PnP sin solución con la cámara sobre el piso")
    return best


def tune_pose(caps, K, rv0, tv0, square_mm, sig_px=0.7, sig_d_mm=8.0, sig_lat_mm=8.0, sig_ang_deg=2.0,
              fit_square=True):
    """Ajuste fino (11-29): además de la pose de la cámara deja moverse un poco cada tablero (adelante,
    lado y giro respecto a lo medido) y el tamaño real del cuadro (impresoras escalan la hoja).

    Mínimos cuadrados con priors: píxeles (sig_px) contra las medidas a mano (sig_*). Así una `d` mal
    medida por 1-2 cm ya no tuerce la pose: el ajuste la corrige y lo reporta. La posición absoluta del
    carro queda amarrada por el promedio de las medidas.

    caps: [{"img": (N,2) px, "d": mm, "lat": mm, "shape": (rows, cols)}]
    """
    from scipy.optimize import least_squares
    locs, imgs = [], []
    for c in caps:
        r, cc = c["shape"]
        jj, ii = np.meshgrid(np.arange(cc), np.arange(r))
        locs.append(np.stack([(jj - (cc - 1) / 2.0).ravel(), ii.ravel()], axis=1).astype(np.float64))
        imgs.append(np.asarray(c["img"], np.float64))
    n = len(caps)

    def floor_pts(p):
        s = square_mm * (1.0 + (p[6] if fit_square else 0.0))
        out = []
        for k, c in enumerate(caps):
            dx, dy, th = p[7 + 3 * k: 10 + 3 * k]
            u, v = locs[k][:, 0] * s, locs[k][:, 1] * s
            ct, st = math.cos(th), math.sin(th)
            out.append(np.stack([c["lat"] + dx + ct * u - st * v,
                                 C.FRONT_OVERHANG_MM + c["d"] + dy + st * u + ct * v], axis=1))
        return out

    def resid(p):
        rv, tv = p[0:3], p[3:6]
        res = []
        for fp, im in zip(floor_pts(p), imgs):
            pr, _ = cv2.projectPoints(np.column_stack([fp, np.zeros(len(fp))]), rv, tv, K, None)
            res.append(((pr.reshape(-1, 2) - im) / sig_px).ravel())
        pri = p[7:].reshape(n, 3) / np.array([sig_lat_mm, sig_d_mm, math.radians(sig_ang_deg)])
        res.append(pri.ravel())
        res.append([p[6] / (0.05 if fit_square else 1.0)])
        return np.concatenate(res)

    p0 = np.concatenate([np.ravel(rv0), np.ravel(tv0), [0.0], np.zeros(3 * n)])
    sol = least_squares(resid, p0, method="lm" if len(p0) < len(resid(p0)) else "trf", x_scale="jac")
    p = sol.x
    fps = floor_pts(p)
    err = []
    for fp, im in zip(fps, imgs):
        pr, _ = cv2.projectPoints(np.column_stack([fp, np.zeros(len(fp))]), p[0:3], p[3:6], K, None)
        err.append(np.linalg.norm(pr.reshape(-1, 2) - im, axis=1))
    per = [{"d": c["d"], "d_fit": round(c["d"] + float(p[8 + 3 * k]), 1), "dd": round(float(p[8 + 3 * k]), 1),
            "dlat": round(float(p[7 + 3 * k]), 1), "dang_deg": round(math.degrees(float(p[9 + 3 * k])), 2),
            "err_px": round(float(err[k].mean()), 2)} for k, c in enumerate(caps)]
    return {"rv": p[0:3].reshape(3, 1), "tv": p[3:6].reshape(3, 1), "square_mm": square_mm * (1.0 + (p[6] if fit_square else 0.0)),
            "err_px": np.concatenate(err), "floor": np.vstack(fps), "per": per}


def pose_report(rv, tv):
    R, _ = cv2.Rodrigues(rv)
    center = (-R.T @ tv).reshape(3)
    axis = R.T @ np.array([0.0, 0.0, 1.0])
    x_img = R.T @ np.array([1.0, 0.0, 0.0])
    return {
        "height_mm": float(center[2]),
        "tilt_deg": math.degrees(math.asin(float(np.clip(-axis[2], -1, 1)))),
        "yaw_deg": math.degrees(math.atan2(float(axis[0]), float(axis[1]))),
        "roll_deg": math.degrees(math.asin(float(np.clip(x_img[2], -1, 1)))),
        "fwd_from_rear_axle_mm": C.WHEELBASE_MM + float(center[1]),
        "right_mm": float(center[0]),
    }


def h_from_pose(rv, tv, K):
    """Homografía imagen -> BEV con los mismos puntos y método que bev.save()."""
    obj = np.asarray(C.CALIB_REAL_MM, dtype=np.float64)
    img, _ = cv2.projectPoints(np.column_stack([obj, np.zeros(len(obj))]), rv, tv, K, None)
    src = img.reshape(-1, 2).astype(np.float32)
    dst = BEVTransformer._real_mm_to_bev_px(C.CALIB_REAL_MM)
    H, _ = cv2.findHomography(src, dst, 0)
    return H, src


def bev_err_mm(H, img, obj):
    """Dónde pone el BEV las esquinas del tablero contra dónde están (mm)."""
    p = cv2.perspectiveTransform(img.reshape(-1, 1, 2).astype(np.float64), H).reshape(-1, 2)
    xy = np.column_stack([(p[:, 0] - C.ROBOT_BEV_X) * C.MM_PER_PX, (C.ROBOT_BEV_Y - p[:, 1]) * C.MM_PER_PX])
    return np.linalg.norm(xy - obj, axis=1)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pos", type=float, action="append", required=True,
                    help="mm de la defensa a la 1a fila de esquinas internas (una por posición del tablero)")
    ap.add_argument("--cols", type=int, default=9)
    ap.add_argument("--rows", type=int, default=6)
    ap.add_argument("--square-mm", type=float, default=25.0)
    ap.add_argument("--save", action="store_true")
    ap.add_argument("--fotos", default="/tmp/calib_bev")
    a = ap.parse_args(argv)

    lens = np.load(str(C.LENS_CALIB_FILE))
    K = lens["newK"].astype(np.float64)
    os.makedirs(a.fotos, exist_ok=True)
    cap = open_camera(C.CAM_INDEX)
    obj_all, img_all = [], []
    try:
        for k, dist in enumerate(a.pos):
            if k:
                input(f"Pon el tablero a {dist:.0f} mm de la defensa y presiona ENTER... ")
            img = grab(cap)
            path = os.path.join(a.fotos, f"pos{k}_{dist:.0f}.png")
            cv2.imwrite(path, img)
            g = corners_grid(img, a.cols, a.rows)
            if g is None:
                print(f"pos {dist:.0f}: NO encontré el tablero {a.cols}x{a.rows} (foto en {path})")
                return 1
            obj_all.append(floor_grid(g.shape, a.square_mm, dist).reshape(-1, 2))
            img_all.append(g.reshape(-1, 2))
            print(f"pos {dist:.0f}: {g.shape[0] * g.shape[1]} esquinas (foto {path})")
    finally:
        cap.release()

    obj, img = np.vstack(obj_all), np.vstack(img_all)
    err, rv, tv = solve_pose(obj, img, K)
    r = pose_report(rv, tv)
    print(f"\nreproyección: media {err.mean():.2f} px, máx {err.max():.2f} px")
    for key, v in r.items():
        print(f"  {key:24s} {v:8.2f}")
    print(f"  config actual: tilt {C.CAMERA_TILT_DEG}, h {C.CAMERA_HEIGHT_MM}, fwd {C.CAMERA_FWD_MM}")

    H, _ = h_from_pose(rv, tv, K)
    old = BEVTransformer(C.CALIB_FILE)
    for name, Hx in (("nueva", H), ("actual", old.H)):
        if Hx is None:
            continue
        print(f"BEV {name:6s}: error en el tablero media {bev_err_mm(Hx, img, obj).mean():.1f} mm, "
              f"máx {bev_err_mm(Hx, img, obj).max():.1f} mm")
    if abs(r["yaw_deg"]) > 3 or abs(r["roll_deg"]) > 3:
        print("AVISO: yaw/roll > 3°: tablero chueco o cámara torcida")
    if err.mean() > 1.5:
        print("AVISO: reproyección alta: tablero no plano, mal medido o --square-mm equivocado")

    if a.save:
        dst = BEVTransformer._real_mm_to_bev_px(C.CALIB_REAL_MM)
        src = cv2.perspectiveTransform(dst.reshape(-1, 1, 2).astype(np.float64), np.linalg.inv(H)).reshape(-1, 2)
        back = cv2.perspectiveTransform(src.reshape(-1, 1, 2), H).reshape(-1, 2)
        if C.CALIB_FILE.exists():
            shutil.copy2(C.CALIB_FILE, str(C.CALIB_FILE) + time.strftime(".bak_%m%d_%H%M"))
        np.savez(str(C.CALIB_FILE), H=H, H_inv=np.linalg.inv(H),
                 reproj_err_px=float(err.mean()), lens_sig=_lens_sig(),
                 back_err_px=float(np.linalg.norm(back - dst, axis=1).mean()))
        print(f"\nGuardado {C.CALIB_FILE} (respaldo .bak_*). Pon en config.py:")
        print(f"CAMERA_TILT_DEG = {r['tilt_deg']:.1f}\nCAMERA_HEIGHT_MM = {r['height_mm']:.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
