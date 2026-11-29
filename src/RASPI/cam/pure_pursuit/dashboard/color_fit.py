"""Bandas HSV automáticas desde muestras de varias fotos, con negativos.

Antes (pestaña de color hasta 11-28): una foto, recuadros, banda = percentiles del color + márgenes
a mano. Nunca se revisaba qué más caía dentro: las fallas reales fueron falsos (cinta naranja ->
rojo, pared rosa -> rojo, piso pálido -> verde; orillas1190, 421).

Ahora: cada recuadro etiquetado de cada foto se junta (SAMPLES). Para cada banda se busca la caja
H×S×V que mete la mayor parte de su color dejando fuera los demás (≤ NEG_MAX de cada uno). Conteo
con histogramas 3D acumulados: miles de cajas candidatas en milisegundos.
"""
from __future__ import annotations

import numpy as np

# Etiquetas del dashboard -> qué banda alimentan.
LABELS = ("Piso", "Rojo", "Verde", "Rosa", "Naranja", "Azul", "Negro")
BANDS = {   # banda: (etiqueta positiva, cruza H=0/180, mínimo S de seguridad, mínimo V)
    "Red": ("Rojo", True, 60, 30),
    "Green": ("Verde", False, 25, 20),
    "Pink": ("Rosa", True, 30, 20),
    "Orange": ("Naranja", False, 60, 60),
    "Blue": ("Azul", False, 40, 30),
}
NEG_MAX = 0.005     # fracción máxima de cada negativo dentro de la banda
COV_TOL = 0.005     # cobertura que se cede para cerrar la banda
POS_MIN_PX = 300    # menos pixeles del color = banda sin muestras suficientes
SB = VB = 4         # S y V en cubetas de 4

SAMPLES: dict[str, list[np.ndarray]] = {k: [] for k in LABELS}
PHOTOS: dict[str, int] = {k: 0 for k in LABELS}
_MAX_PER_RECT = 6000


def add(hsv: np.ndarray, rects: list[dict]) -> dict:
    seen = set()
    rng = np.random.default_rng(len(rects) + sum(len(v) for v in SAMPLES.values()))
    for r in rects:
        lab = r.get("label")
        if lab not in SAMPLES:
            continue
        h, w = hsv.shape[:2]
        x0 = int(max(0, min(w - 1, r["x"]))); y0 = int(max(0, min(h - 1, r["y"])))
        x1 = int(max(x0 + 1, min(w, r["x"] + r["w"]))); y1 = int(max(y0 + 1, min(h, r["y"] + r["h"])))
        px = hsv[y0:y1, x0:x1].reshape(-1, 3)
        if len(px) > _MAX_PER_RECT:
            px = px[rng.choice(len(px), _MAX_PER_RECT, replace=False)]
        SAMPLES[lab].append(px.copy())
        seen.add(lab)
    for lab in seen:
        PHOTOS[lab] += 1
    return counts()


def counts() -> dict:
    return {k: {"px": int(sum(len(a) for a in SAMPLES[k])), "fotos": PHOTOS[k]} for k in LABELS}


def reset() -> dict:
    for k in LABELS:
        SAMPLES[k].clear()
        PHOTOS[k] = 0
    return counts()


def _all(lab: str) -> np.ndarray:
    return np.concatenate(SAMPLES[lab]) if SAMPLES[lab] else np.zeros((0, 3), np.uint8)


def _cum(px: np.ndarray, shift: int) -> np.ndarray:
    """T[h, s, v] = # pixeles con H' < h, S >= s*SB, V >= v*VB, con H' = (H + shift) % 180."""
    hist = np.zeros((180, 256 // SB, 256 // VB), np.float64)
    if len(px):
        hh = (px[:, 0].astype(int) + shift) % 180
        np.add.at(hist, (hh, px[:, 1] // SB, px[:, 2] // VB), 1.0)
    suf = hist[:, ::-1, ::-1].cumsum(1).cumsum(2)[:, ::-1, ::-1]
    return np.concatenate([np.zeros((1,) + suf.shape[1:]), suf.cumsum(0)])


def _circ_center(h: np.ndarray) -> float:
    a = h.astype(float) * (2 * np.pi / 180.0)
    return (np.degrees(np.arctan2(np.sin(a).mean(), np.cos(a).mean())) / 2.0) % 180.0


def fit_band(name: str) -> dict:
    lab, wrap, s_floor, v_floor = BANDS[name]
    pos = _all(lab)
    if len(pos) < POS_MIN_PX:
        return {"ok": False, "why": f"faltan muestras de {lab} ({len(pos)} px)"}
    shift = int(round(90 - _circ_center(pos[:, 0]))) % 180     # el color queda centrado en H'=90
    negs = {k: _all(k) for k in LABELS if k != lab and SAMPLES[k]}
    Tp = _cum(pos, shift)
    Tn = {k: _cum(v, shift) for k, v in negs.items()}
    hp = (pos[:, 0].astype(int) + shift) % 180
    los = sorted({int(np.percentile(hp, q)) - m for q in (0.5, 1, 2, 5) for m in (0, 2, 4)})
    his = sorted({int(np.percentile(hp, q)) + m for q in (95, 98, 99, 99.5) for m in (0, 2, 4)})
    s0, v0 = s_floor // SB, v_floor // VB
    best = None
    for lo in los:
        for hi in his:
            lo_, hi_ = max(0, lo), min(179, hi)
            if hi_ <= lo_:
                continue
            cov = (Tp[hi_ + 1] - Tp[lo_])[s0:, v0:] / len(pos)
            neg = np.zeros_like(cov)
            for k, T in Tn.items():
                neg = np.maximum(neg, (T[hi_ + 1] - T[lo_])[s0:, v0:] / len(negs[k]))
            ok = neg <= NEG_MAX
            score = np.where(ok, cov, cov - 4.0 * neg - 1.0)       # primero las que cumplen
            top = float(score.max())
            # Entre las que meten lo mismo (±COV_TOL), la más cerrada (S y V mínimos más altos): deja
            # margen contra lo que no se muestreó (madera, ropa, reflejos).
            near = np.argwhere(score >= top - COV_TOL)
            i = tuple(near[np.lexsort((near[:, 1], near[:, 0]))[-1]])
            cand = (round(top / COV_TOL), -(hi_ - lo_), lo_, hi_, (i[0] + s0) * SB, (i[1] + v0) * VB,
                    float(cov[i]), float(neg[i]))
            if best is None or cand[:2] > best[:2]:
                best = cand
    _, _, lo, hi, smin, vmin, cov, neg = best
    # H' -> H real; si cruza 0/180 son dos rangos.
    a, b = (lo - shift) % 180, (hi - shift) % 180
    lo3, hi3 = [int(smin), int(vmin)], [255, 255]
    ranges = ([[[a] + lo3, [b] + hi3]] if a <= b else [[[0] + lo3, [b] + hi3], [[a] + lo3, [179] + hi3]])
    if not wrap and len(ranges) > 1:
        return {"ok": False, "why": f"{lab}: el tono cruza 0/180 y esta banda no lo admite"}
    return {"ok": True, "ranges": ranges, "pos": round(100 * cov, 1), "neg_max": round(100 * neg, 2),
            "cumple": bool(neg <= NEG_MAX)}


def coverage(ranges: list) -> dict:
    """% de cada etiqueta dentro de los rangos [[lo, hi], ...]."""
    out = {}
    for k in LABELS:
        px = _all(k)
        if not len(px):
            continue
        m = np.zeros(len(px), bool)
        for lo, hi in ranges:
            lo, hi = np.asarray(lo), np.asarray(hi)
            m |= np.all((px >= lo) & (px <= hi), axis=1)
        out[k] = round(100.0 * float(m.mean()), 2)
    return out


def fit_all(current: dict) -> dict:
    """current: {banda: ranges vigentes}. Devuelve propuesta + cobertura nueva y actual."""
    out = {}
    for name in BANDS:
        r = fit_band(name)
        if r["ok"]:
            r["cov_new"] = coverage(r["ranges"])
        if current.get(name):
            r["cov_cur"] = coverage(current[name])
            r["cur"] = current[name]
        out[name] = r
    return out
