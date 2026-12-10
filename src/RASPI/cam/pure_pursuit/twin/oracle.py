"""Percepción calculada (TWIN_ORACULO=1): lo que la Pi saca de la cámara, directo de la geometría.

Sustituye render_camera + Vision.detect_on + warp del BEV:
  - cajas Red/Green: las caras de señales, paredes y maderas se pintan con el MISMO orden del pintor
    y la misma proyección que render_camera, pero en una rejilla de etiquetas a 1/SCALE y sin piso;
    de ahí salen contornos -> cajas con los mismos filtros de Vision.process_color;
  - rosa del cajón (INICIO / búsqueda de parking): máscara de maderas magenta (+ rojo, que cae en el
    rango PARK_PINK_HSV) subida al tamaño del cuadro;
  - BEV: piso, isla, cintas naranja/azul y la "sombra" de cada señal (el punto elevado cae en el piso
    sobre su rayo, igual que lo haría el warp), dibujado directo en el plano del BEV.
El tracker de la naranja, el mapa y el localizador de la Pi corren sin cambios sobre ese BEV.
Ruido de caja opcional (TWIN_ORACULO_NOISE, JSON), medido contra detect_on (ver resultado_G2.md).
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field

import cv2
import numpy as np

from .. import config as C
from ..wro_field import INNER_HALF_MM, OUTER_HALF_MM, blue_segments, orange_segments
from .camera import BLUE_BGR, FLOOR_BGR, GREEN_BGR, MAGENTA_BGR, ORANGE_BGR, RED_BGR, WALL_BGR

_LABEL = {tuple(RED_BGR): 1, tuple(GREEN_BGR): 2, tuple(MAGENTA_BGR): 3}


@dataclass
class OracleFrame:
    positions: dict
    bev_bgr: np.ndarray
    has_orange: bool
    shape: tuple         # (alto, ancho) del cuadro virtual
    lab: np.ndarray      # rejilla de etiquetas (para el rosa, que solo se calcula si alguien lo pide)
    oracle: object
    truth: dict = field(default_factory=dict)   # cajas sin ruido (para medir)
    black: np.ndarray | None = None             # cuadro negro compartido (nadie pinta con oráculo)
    _pink: tuple | None = None

    @property
    def pink(self):
        if self._pink is None:
            self._pink = self.oracle._pink(self.lab)
        return self._pink


class Oracle:
    def __init__(self, cam, bev, scale: int = 2, rng=None, noise: dict | None = None):
        self.cam, self.bev, self.s = cam, bev, int(scale)
        p = cam.params
        self.W, self.H = int(p.width), int(p.height)
        self.rng = rng if rng is not None else np.random.default_rng(0)
        raw = os.environ.get("TWIN_ORACULO_NOISE")
        # Medido (8 carreras, 6635 cajas, resultado_G2.md): detect_on - oráculo, px. Bajo 70 px de alto (lejos, cerca del
        # área mínima) la visión pierde ~1 % de las cajas. TWIN_ORACULO_NOISE=0 lo apaga; o un JSON propio.
        self.noise = noise if noise is not None else (None if raw == "0" else json.loads(raw) if raw else dict(
            bias=(-0.5, -1.0, -1.2, -1.1), sd=(0.8, 0.7, 1.3, 1.0), drop=[(70, 0.01)]))
        from ..wro_field import LINE_MM
        half = LINE_MM / 2.0
        quads, cols, is_or = [], [], []
        for segs, bgr, orange in ((orange_segments(), ORANGE_BGR, True), (blue_segments(), BLUE_BGR, False)):
            for sg in segs:
                quads.append(np.asarray(cam._ribbon(*sg, half), dtype=np.float64)[:, :2])
                cols.append(bgr); is_or.append(orange)
        self._tape_xy = np.concatenate(quads)
        self._tape_col, self._tape_or = cols, np.array(is_or)
        o, i = OUTER_HALF_MM, INNER_HALF_MM
        self._sq = np.array([[-o, -o], [o, -o], [o, o], [-o, o], [-i, -i], [i, -i], [i, i], [-i, i]], dtype=np.float64)
        self._items_cache = None
        self._lab_cache = None
        self._black = np.zeros((self.H, self.W, 3), np.uint8)
        self.black = self._black

    # ── pose de la cámara ────────────────────────────────────────────────
    def _cam_pose(self, px, py, ph):
        from .world import robot_to_world
        p = self.cam.params
        ox, oy = robot_to_world(p.right_mm, p.forward_from_rear_axle_mm, px, py, ph)
        h = math.radians(ph)
        return ox, oy, math.sin(h), math.cos(h)

    # ── cajas ────────────────────────────────────────────────────────────
    def _labels(self, track, ox, oy, sh, ch):
        cam, s = self.cam, self.s
        pts, n_rib, colors = cam._scene(track)
        key = id(colors)
        if self._lab_cache is None or self._lab_cache[0] != key:
            self._lab_cache = (key, np.array([_LABEL.get(tuple(c), 0) for c in colors[n_rib:]], dtype=np.uint8))
        lab_q = self._lab_cache[1]
        cam_all = cam._to_cam(pts, ox, oy, cam.params.height_mm, sh, ch).reshape(-1, 4, 3)[n_rib:]
        z = cam_all[:, :, 2]
        front = z >= 8.0
        whole = front.all(axis=1)
        part = front.any(axis=1) & ~whole
        uv = np.zeros((len(cam_all), 4, 2))
        if whole.any():
            uv[whole] = cam._project(np.roll(cam_all[whole], -1, axis=1).reshape(-1, 3)).reshape(-1, 4, 2)
        # fuera de imagen o proyección absurda: no pinta (mismo criterio que render_camera)
        vis = whole & (np.abs(uv).max(axis=(1, 2)) <= 20000) & (uv[:, :, 0].max(axis=1) >= 0) & (
            uv[:, :, 0].min(axis=1) < self.W) & (uv[:, :, 1].max(axis=1) >= 0) & (uv[:, :, 1].min(axis=1) < self.H)
        uvi = np.rint(uv / s).astype(np.int32)
        img = np.full((self.H // s, self.W // s), 255, np.uint8)
        cand = np.flatnonzero(vis | part)
        order = cand[np.argsort(-z[cand].mean(axis=1), kind="stable")]
        fill = cv2.fillConvexPoly
        for i in order.tolist():
            if vis[i]:
                fill(img, uvi[i], int(lab_q[i]))
            else:
                poly = cam._clip_near(cam_all[i])
                if len(poly) < 3:
                    continue
                q = cam._project(np.asarray(poly, dtype=np.float64))
                if np.abs(q).max() <= 20000:
                    fill(img, np.rint(q / s).astype(np.int32), int(lab_q[i]))
        return img

    def _boxes(self, lab, min_area):
        s = self.s
        out = {}
        for name, k in (("Red", 1), ("Green", 2)):
            m = (lab == k).astype(np.uint8) * 255
            objs = []
            if np.count_nonzero(m) >= min(500.0, min_area) / (s * s):
                cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                for cnt in cs:
                    area = cv2.contourArea(cnt) * s * s
                    if area <= min_area:
                        continue
                    x, y, w, h = cv2.boundingRect(cnt)
                    sol = area / float(w * h * s * s) if w * h else 0.0
                    asp = max(w, h) / max(1, min(w, h))
                    if sol < 0.2 or (asp > 2.2 and sol < 0.55):
                        continue
                    objs.append((x * s, y * s, w * s, h * s))
            out[name] = objs
        return out

    def _noisy(self, truth):
        nz = self.noise
        if not nz:
            return truth
        rng = self.rng
        out = {}
        for name, boxes in truth.items():
            res = []
            for (x, y, w, h) in boxes:
                # no-detección por altura de la caja (distancia): tabla [[h_max_px, prob], ...]
                p = next((pr for hm, pr in nz.get("drop", []) if h <= hm), 0.0)
                if p and rng.random() < p:
                    continue
                bx, by, bw, bh = nz.get("bias", (0, 0, 0, 0))
                sx, sy, sw, sh_ = nz.get("sd", (0, 0, 0, 0))
                # error en píxeles (no relativo): centro, borde inferior, ancho y alto
                cx = x + w / 2.0 + bx + rng.normal(0, sx)
                bot = y + h + by + rng.normal(0, sy)
                w2 = max(4.0, w + bw + rng.normal(0, sw))
                h2 = max(4.0, h + bh + rng.normal(0, sh_))
                res.append((int(round(cx - w2 / 2)), int(round(bot - h2)), int(round(w2)), int(round(h2))))
            out[name] = res
        return out

    # ── rosa ─────────────────────────────────────────────────────────────
    def _pink(self, lab):
        from ..runtime_nuevo import pink_ratio_mask
        m = ((lab == 3) | (lab == 1)).astype(np.uint8)
        full = cv2.resize(m, (self.W, self.H), interpolation=cv2.INTER_NEAREST) * 255
        y0 = int(self.H * getattr(C, "PARK_PINK_ROI_TOP", 0.12))
        return pink_ratio_mask(full[y0:, :], self.H, self.W, y0)

    # ── BEV ──────────────────────────────────────────────────────────────
    def _ground(self, xy, z, ox, oy, sh, ch):
        """(N,2) mundo + altura z (escalar o (N,)) -> (N,2) píxeles BEV (lo que vería el warp del piso)."""
        p = self.cam.params
        dx, dy = xy[:, 0] - ox, xy[:, 1] - oy
        r = dx * ch - dy * sh
        f = dx * sh + dy * ch
        k = p.height_mm / np.maximum(p.height_mm - z, 25.0)
        lat = r * k + p.right_mm
        fwd = f * k - self.cam.behind_front_mm
        return np.column_stack([C.ROBOT_BEV_X + lat / C.MM_PER_PX, C.ROBOT_BEV_Y - fwd / C.MM_PER_PX])

    def _bev(self, track, ox, oy, sh, ch):
        W, H = int(C.BEV_W), int(C.BEV_H)
        img = np.zeros((H, W, 3), np.uint8)
        fill = cv2.fillConvexPoly
        sq = self._ground(self._sq, 0.0, ox, oy, sh, ch)
        fill(img, np.rint(sq[:4]).astype(np.int32), FLOOR_BGR)
        fill(img, np.rint(sq[4:]).astype(np.int32), WALL_BGR)
        g = self._ground(self._tape_xy, 0.0, ox, oy, sh, ch).reshape(-1, 4, 2)
        on = (g[:, :, 0].max(axis=1) >= 0) & (g[:, :, 0].min(axis=1) < W) & (g[:, :, 1].max(axis=1) >= 0) & (g[:, :, 1].min(axis=1) < H)
        gi = np.rint(g).astype(np.int32)
        for i in np.flatnonzero(on).tolist():
            fill(img, gi[i], self._tape_col[i])
        has_orange = bool((on & self._tape_or).any())
        # señales y maderas: caja de 0 a su altura; la "sombra" (convexa) del piso hasta el punto elevado
        sx, sy, hx, hy, hz, cols = self._items(track)
        d = (sx - ox) * sh + (sy - oy) * ch
        sel = np.flatnonzero((d <= 1500.0) & (d >= -300.0))
        sel = sel[np.argsort(-d[sel], kind="stable")]   # lejos -> cerca
        if len(sel):
            cx = np.stack([sx - hx, sx + hx, sx + hx, sx - hx], axis=1)[sel]
            cy = np.stack([sy - hy, sy - hy, sy + hy, sy + hy], axis=1)[sel]
            xy = np.stack([cx, cy], axis=-1)                       # (m,4,2)
            lo = self._ground(xy.reshape(-1, 2), 0.0, ox, oy, sh, ch).reshape(-1, 4, 2)
            hi = self._ground(xy.reshape(-1, 2), np.repeat(hz[sel], 4), ox, oy, sh, ch).reshape(-1, 4, 2)
            both = np.concatenate([lo, hi], axis=1).astype(np.float32)
            for j, i in enumerate(sel.tolist()):
                hull = cv2.convexHull(both[j])
                fill(img, np.rint(hull).astype(np.int32).reshape(-1, 2), cols[i])
        return img, has_orange

    def _items(self, track):
        key = (id(track.signs), len(track.signs), tuple((q.x, q.y, q.color, q.height_mm) for q in track.signs), id(track.barriers))
        if self._items_cache is not None and self._items_cache[0] == key:
            return self._items_cache[1]
        from ..wro_field import SIGN_MM
        h_sign = self.cam.params.sign_height_mm
        rows = []
        for sg in track.signs:
            rows.append((sg.x, sg.y, SIGN_MM / 2.0, SIGN_MM / 2.0, sg.height_mm or h_sign, RED_BGR if sg.color == "Red" else GREEN_BGR))
        for box in track.barriers:
            xs = [q[0] for q in box]; ys = [q[1] for q in box]
            rows.append(((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, (max(xs) - min(xs)) / 2, (max(ys) - min(ys)) / 2, h_sign, MAGENTA_BGR))
        a = np.array([r[:5] for r in rows], dtype=np.float64).reshape(-1, 5)
        out = (a[:, 0], a[:, 1], a[:, 2], a[:, 3], a[:, 4], [r[5] for r in rows])
        self._items_cache = (key, out)
        return out

    # ── API ──────────────────────────────────────────────────────────────
    def frame(self, track, px, py, ph, min_area=1000.0) -> OracleFrame:
        ox, oy, sh, ch = self._cam_pose(px, py, ph)
        lab = self._labels(track, ox, oy, sh, ch)
        truth = self._boxes(lab, float(min_area))
        bev_img, has_or = self._bev(track, ox, oy, sh, ch)
        return OracleFrame(self._noisy(truth), bev_img, has_or, (self.H, self.W), lab, self, truth, self._black)
