# Ajuste de dirección: juego b (unidades de servo, centrado) + retardo de 1er orden tau + ganancia izq/der + centro.
# Reproduce la serie srv del ACK por el modelo y minimiza el error de Δyaw por ventana contra el yaw medido.
# El gemelo se ajusta igual (ACK muestreado a la misma tasa del tele real) para validar el método.
# uso: fitsteer.py real 1110,1111,...   |  fitsteer.py twin <glob semillas>
import sys, json, glob, re, csv, math
import numpy as np

DT = 0.005


def real(runs):
    out = []
    for n in runs:
        A = []
        for ln in open(f"/Users/jesse/fox-coord.noindex/runs_1209/orillas{n}_tele.jsonl", errors="ignore"):
            try:
                s = json.loads(ln).get("s") or {}
            except ValueError:
                continue
            a = s.get("ack")
            if isinstance(a, dict) and a.get("od") is not None and a.get("est"):
                A.append((s["t"], a["est"], float(a["srv"]), float(a["yaw"]), float(a["od"])))
        out.append(A)
    return out


def twin(dirs, hz=10.0):
    out = []
    for d in dirs:
        A, last = [], -1
        for r in csv.DictReader(open(d + "/trace.csv")):
            t = float(r["t"])
            if t - last < 1 / hz:
                continue
            a = dict(m.groups() for m in re.finditer(r"(\w+)=([^,]+)", r["ack"] or ""))
            try:
                A.append((t, a["est"], float(a["srv"]), float(a["yaw"]), float(a["od"]))); last = t
            except (KeyError, ValueError):
                pass
        out.append(A)
    return out


def segments(A):
    """tramos continuos en est S (vueltas), con od creciente"""
    seg, cur = [], []
    for x in A:
        if x[1] == "S" and (not cur or (x[0] - cur[-1][0] < 0.3 and x[4] >= cur[-1][4])):
            cur.append(x)
        else:
            if len(cur) > 20:
                seg.append(cur)
            cur = [x] if x[1] == "S" else []
    if len(cur) > 20:
        seg.append(cur)
    return seg


def prep(segs):
    """por tramo: rejilla fina de srv (retención) y od interpolado; ventanas de ~0.3 s con Δyaw medido"""
    P = []
    for s in segs:
        t = np.array([x[0] for x in s]); u = np.array([x[2] for x in s]); od = np.array([x[4] for x in s])
        yaw = np.unwrap(np.radians([x[3] for x in s]))
        tg = np.arange(t[0], t[-1], DT)
        ug = u[np.searchsorted(t, tg, side="right") - 1]      # el ACK reporta el comando vigente
        odg = np.interp(tg, t, od)
        idx = np.minimum(np.searchsorted(tg, t), len(tg) - 1)
        P.append((tg, ug, odg, idx, yaw, t))
    return P


def simulate(ug, b, tau):
    p = np.empty_like(ug); w = np.empty_like(ug)
    pp = ug[0]; ww = ug[0]; a = DT / tau if tau > 0 else 1.0
    for i, x in enumerate(ug):
        if x > pp + b / 2: pp = x - b / 2
        elif x < pp - b / 2: pp = x + b / 2
        ww += (pp - ww) * min(a, 1.0)
        w[i] = ww
    return w


def design(P, b, tau, step=3):
    """filas: Δyaw medido (rad) en ventanas de `step` muestras ≈ ∫ k(w) dod, k = gL*max(w-c,0)+gR*min(w-c,0) (°/m*u)"""
    X, Y = [], []
    for tg, ug, odg, idx, yaw, t in P:
        w = simulate(ug, b, tau)
        dod = np.diff(odg, prepend=odg[0]) / 1000.0  # m
        for j in range(0, len(idx) - step, step):
            i0, i1 = idx[j], idx[j + step]
            if odg[i1] - odg[i0] < 60:
                continue
            X.append((w[i0:i1], dod[i0:i1])); Y.append(yaw[j + step] - yaw[j])
    return X, np.array(Y)


def fit_lin(X, Y, c):
    # Δyaw[rad] = sum dod*(gL*max(w-c,0)+gR*min(w-c,0)) * pi/180
    A = np.array([[np.sum(d * np.maximum(w - c, 0)), np.sum(d * np.minimum(w - c, 0))] for w, d in X]) * math.pi / 180
    g, *_ = np.linalg.lstsq(A, Y, rcond=None)
    r = Y - A @ g
    return g, float(np.sqrt(np.mean(r ** 2)))


def search(P):
    best = None
    for b in (0, 4, 8, 12, 14, 16, 18, 20, 22, 24, 28, 32):
        for tau in (0.02, 0.06, 0.10, 0.14, 0.18, 0.24, 0.30):
            X, Y = design(P, b, tau)
            for c in np.arange(76, 92, 1.0):
                g, e = fit_lin(X, Y, c)
                if best is None or e < best[0]:
                    best = (e, b, tau, c, g)
    return best


if __name__ == "__main__":
    A = real(sys.argv[2].split(",")) if sys.argv[1] == "real" else twin(sorted(glob.glob(sys.argv[2])))
    P = prep([s for a in A for s in segments(a)])
    e, b, tau, c, g = search(P)
    print(f"{sys.argv[1]} {sys.argv[2][-40:]}: juego b={b} u (servo) tau={tau:.2f} s centro={c:.0f} ganancia izq={g[0]:.2f} der={g[1]:.2f} °/m/u  izq/der={g[0]/g[1]:.2f}  rms Δyaw={math.degrees(e):.2f}° ventanas")
    # perfil del error vs b con el resto óptimo (para ver qué tan definido está b)
    for bb in (0, 8, 12, 16, 20, 24, 28):
        X, Y = design(P, bb, tau); ee = min(fit_lin(X, Y, cc)[1] for cc in np.arange(76, 92, 1.0))
        print(f"   b={bb:2d} tau={tau:.2f}: rms {math.degrees(ee):.3f}°")
