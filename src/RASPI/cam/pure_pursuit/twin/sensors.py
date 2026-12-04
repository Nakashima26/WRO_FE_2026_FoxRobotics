"""Modelos de sensores (HC-SR04, ToF, encoder, gyro)."""

from __future__ import annotations

import functools
import math
import os
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from .params import BnoParams, EncoderParams, GyroParams, ToFParams, UltrasonicParams, max_wheel_deg
from .world import World, robot_to_world


@dataclass
class Pose:
    x: float
    y: float
    heading_deg: float


def _body_dir_world(heading_deg: float, direction_deg: float) -> np.ndarray:
    """direction_deg: 0 adelante cuerpo, +90 derecha."""
    h = math.radians(heading_deg)
    fwd = np.array([math.sin(h), math.cos(h)], dtype=np.float64)
    right = np.array([math.cos(h), -math.sin(h)], dtype=np.float64)
    a = math.radians(direction_deg)
    d = math.cos(a) * fwd + math.sin(a) * right
    n = float(np.linalg.norm(d))
    return d / n if n > 1e-12 else fwd


@functools.lru_cache(maxsize=None)
def _body_dirs(start: float, stop: float, step: float) -> tuple[np.ndarray, np.ndarray]:
    """(ángulos, direcciones en el cuerpo) del abanico de un sensor; no dependen de la pose.
    Solo lectura: el mismo arreglo se reusa en cada lectura."""
    angles = np.arange(start, stop, step)
    return angles, np.stack([_body_dir_world(0.0, a) for a in angles], axis=0)


class Ultrasonic:
    def __init__(self, params: UltrasonicParams, rng: np.random.Generator) -> None:
        self.params = params
        self.rng = rng
        self.last_debug: dict = {}

    def echo_us(self, sensor_id: int, world: World, pose: Pose) -> int:
        p = self.params
        mount = p.mounts[sensor_id]
        ox, oy = robot_to_world(mount.right_mm, mount.forward_mm, pose.x, pose.y, pose.heading_deg)
        origin = np.array([ox, oy], dtype=np.float64)

        angles, dirs_body = _body_dirs(
            mount.direction_deg - p.cone_half_deg,
            mount.direction_deg + p.cone_half_deg + 0.5 * p.ray_step_deg,
            p.ray_step_deg,
        )
        # Rotar al mundo
        h = math.radians(pose.heading_deg)
        # body: x right, y forward -> world: same as robot_to_world Jacobian
        dirs = np.column_stack(
            [
                dirs_body[:, 0] * math.cos(h) + dirs_body[:, 1] * math.sin(h),
                -dirs_body[:, 0] * math.sin(h) + dirs_body[:, 1] * math.cos(h),
            ]
        )
        norms = np.linalg.norm(dirs, axis=1, keepdims=True)
        dirs = dirs / np.maximum(norms, 1e-12)

        origins = np.broadcast_to(origin, dirs.shape)
        dists, mat_i, normals, _obj = world.cast(origins, dirs, p.max_range_mm)

        valid = np.zeros(len(angles), dtype=bool)
        for i in range(len(angles)):
            if mat_i[i] < 0 or dists[i] >= p.max_range_mm - 1e-6:
                continue
            mat = world.material_name(int(mat_i[i]))
            cos_inc = abs(float(np.dot(dirs[i], normals[i])))
            cos_inc = min(1.0, max(0.0, cos_inc))
            inc_deg = math.degrees(math.acos(cos_inc))
            if mat == "sign":
                valid[i] = True
            elif inc_deg <= p.max_incidence_deg:
                valid[i] = True

        if not np.any(valid):
            self.last_debug = {"sensor_id": sensor_id, "hits": 0, "d_mm": None}
            return 0

        d_mm = float(np.min(dists[valid]))
        noise = self.rng.normal(0.0, p.noise_sigma_mm)
        d_mm = max(0.0, d_mm * (1.0 + self.rng.normal(0.0, p.noise_rel)) + noise)
        echo = int(round(2.0 * d_mm / p.sound_mm_per_us))
        self.last_debug = {"sensor_id": sensor_id, "hits": int(np.sum(valid)), "d_mm": d_mm}
        return max(0, echo)


class ToF:
    def __init__(self, params: ToFParams, rng: np.random.Generator) -> None:
        self.params = params
        self.rng = rng
        # Estado POR sensor: el firmware lee los 4 en el mismo instante; con un
        # solo reloj compartido, 1..3 devolvían la lectura retenida del 0.
        self._last_sample_t: dict[int, float] = {}
        self._held_mm: dict[int, int] = {}
        self._valid_threshold = self._calibrate_threshold()
        self.park_roi = False   # el sim lo sube cuando empieza el parking (pkf >= 0)

    def _calibrate_threshold(self) -> float:
        """Señal normalizada mínima: pared negra a black_wall_max_mm, incidencia normal."""
        d = self.params.black_wall_max_mm
        sig = self.params.reflectivity["wall"] * 1.0 / (d * d)
        return sig * 0.95

    def _sensor_value(self, table: tuple[float, ...], fallback: float, sensor_id: int) -> float:
        """sensor_id es índice de p.mounts (0=L 1=R 2=atrás 3=frente); fuera de rango, el valor por defecto."""
        return table[sensor_id] if 0 <= sensor_id < len(table) else fallback

    def read_mm(self, sensor_id: int, world: World, pose: Pose | Callable[[], Pose], t: float) -> int:
        """Return a held reading, resolving a deferred pose only for a new sample."""
        p = self.params
        period = self._sensor_value(p.sample_period_s_by_id, p.sample_period_s, sensor_id)
        if t - self._last_sample_t.get(sensor_id, -1e9) < period - 1e-9:
            return self._held_mm.get(sensor_id, -1)
        self._last_sample_t[sensor_id] = t
        if not 0 <= sensor_id < len(p.mounts):
            self._held_mm[sensor_id] = -1
            return -1
        if callable(pose):
            pose = pose()
        max_mm = self._sensor_value(p.max_range_mm_by_id, p.max_range_mm, sensor_id)
        mount = p.mounts[sensor_id]
        ox, oy = robot_to_world(mount.right_mm, mount.forward_mm, pose.x, pose.y, pose.heading_deg)
        origin = np.array([ox, oy], dtype=np.float64)

        half = p.half_fov_deg
        if p.roi_fov:
            roi = 16 if sensor_id == 3 or (sensor_id in p.park_roi_ids and self.park_roi) else 8
            half = math.degrees(math.atan(roi / 16.0 * math.tan(math.radians(p.roi16_half_deg))))
        angles, dirs_body = _body_dirs(
            mount.direction_deg - half,
            mount.direction_deg + half + 0.5 * p.ray_step_deg,
            p.ray_step_deg,
        )
        h = math.radians(pose.heading_deg)
        dirs = np.column_stack(
            [
                dirs_body[:, 0] * math.cos(h) + dirs_body[:, 1] * math.sin(h),
                -dirs_body[:, 0] * math.sin(h) + dirs_body[:, 1] * math.cos(h),
            ]
        )
        norms = np.linalg.norm(dirs, axis=1, keepdims=True)
        dirs = dirs / np.maximum(norms, 1e-12)
        origins = np.broadcast_to(origin, dirs.shape)
        dists, mat_i, normals, _obj = world.cast(origins, dirs, max_mm)

        # Vectorizado sobre los rayos; mismas operaciones por elemento que el bucle
        # anterior (np.dot de 2 = d0*n0 + d1*n1, round mitad-par), así es idéntico.
        keep = np.flatnonzero((mat_i >= 0) & (dists <= max_mm - 1e-3))
        clusters: dict[tuple[int, int], list[tuple[float, float]]] = {}
        ccos: dict[tuple[int, int], float] = {}
        if keep.size:
            mk, dk = mat_i[keep], dists[keep]
            dv, nv = dirs[keep], normals[keep]
            cos_inc = np.clip(np.abs(dv[:, 0] * nv[:, 0] + dv[:, 1] * nv[:, 1]), 0.0, 1.0)
            refl = np.array([p.reflectivity.get(world.material_name(int(m)), 0.04) for m in mk])
            signal = refl * cos_inc / (dk * dk)
            for m, b, d, s, c in zip(mk.tolist(), np.round(dk / 50.0).astype(np.int64).tolist(),
                                  dk.tolist(), signal.tolist(), cos_inc.tolist()):
                clusters.setdefault((m, b), []).append((d, s))
                ccos[(m, b)] = ccos.get((m, b), 0.0) + c * s

        if not clusters:
            self._held_mm[sensor_id] = -1
            return -1

        best_key = max(clusters, key=lambda k: sum(s for _, s in clusters[k]))
        pts = clusters[best_key]
        total_sig = sum(s for _, s in pts)
        mean_d = sum(d * s for d, s in pts) / total_sig
        norm_sig = total_sig / len(pts)

        if norm_sig < self._valid_threshold or mean_d > max_mm:
            self._held_mm[sensor_id] = -1
            return -1

        if sensor_id in p.short_map_ids:
            xs, ys = p.short_map_by_id.get(sensor_id, (p.short_map_true_mm, p.short_map_read_mm))
            mean_d = mean_d + ys[0] - xs[0] if mean_d < xs[0] else float(np.interp(mean_d, xs, ys))
        # Sesgo lateral reproducible del banco de referencias.
        short_bias = os.environ.get("TWIN_TOF_SHORT_K")
        if short_bias and sensor_id in (0, 1):
            mean_d *= 1.0 - float(short_bias) * max(0.0, mean_d - 450.0) / 1000.0
        sigma = p.noise_sigma_mm
        near = mean_d < self._sensor_value(p.near_ok_mm_by_id, 0.0, sensor_id)
        if sensor_id in p.long_map_ids:
            xs, ys = p.long_map_true_mm, p.long_map_read_mm
            mean_d = mean_d + ys[0] - xs[0] if mean_d < xs[0] else (
                mean_d + ys[-1] - xs[-1] if mean_d > xs[-1] else float(np.interp(mean_d, xs, ys)))
            sigma = p.noise_sigma_mm if near else p.long_noise_sigma_mm
        if p.oblique_deg and sensor_id in p.short_map_ids:   # sesgo oblicuo medido: el cono ancho lee corto en ángulo
            inc = math.degrees(math.acos(min(1.0, ccos[best_key] / total_sig)))
            mean_d += float(np.interp(inc, p.oblique_deg, p.oblique_bias_mm))
        noise = self.rng.normal(0.0, sigma)
        out = mean_d * (1.0 + self.rng.normal(0.0, p.noise_rel)) + noise
        # El firmware tira todo lo que no sea status 0 (-1).
        ok = 1.0 if near else self._sensor_value(p.status_ok_prob_by_id, 1.0, sensor_id)
        if (ok < 1.0 and self.rng.random() >= ok) or out > self._sensor_value(p.max_read_mm_by_id, 1e9, sensor_id):
            self._held_mm[sensor_id] = -1
            return -1
        self._held_mm[sensor_id] = int(round(max(0.0, out)))
        return self._held_mm[sensor_id]


class Encoder:
    def __init__(self, params: EncoderParams, rng: np.random.Generator) -> None:
        self.params = params
        self.rng = rng
        self.count = 0
        self._frac = 0.0
        self._slip_bias = 1.0 + float(rng.normal(0.0, params.slip_bias_sigma))

    def update(self, ds_true: float, wheel_deg: float, accel: float, steering_max_deg: float,
               wheel_speed_mm_s: float = 0.0) -> None:
        p = self.params
        slip = self._slip_bias
        slip += math.copysign(min(p.slip_c_acc_cap, abs(p.slip_c_acc * accel)), p.slip_c_acc)
        if steering_max_deg > 1e-6:
            slip += p.slip_c_scrub * (abs(wheel_deg) / steering_max_deg) ** 2
        slip += p.slip_c_speed * abs(wheel_speed_mm_s)
        slip = max(0.0, slip)
        # Acumulador fraccional: redondear cada sub-paso de 1 ms sesgaba la cuenta.
        self._frac += ds_true * p.counts_per_mm * slip
        n = int(self._frac)
        self._frac -= n
        self.count += n


class Gyro:
    def __init__(self, params: GyroParams, rng: np.random.Generator) -> None:
        self.params = params
        self.rng = rng
        self._bias = float(rng.normal(0.0, params.bias_sigma_dps))
        self._scale = 1.0 + float(rng.normal(0.0, params.scale_error_sigma))
        self._last_t: float | None = None

    def read(self, true_rate_ccw_dps: float, t: float) -> float:
        p = self.params
        if self._last_t is not None:
            dt = max(0.0, t - self._last_t)
            self._bias += float(self.rng.normal(0.0, p.bias_walk_dps_per_sqrt_s * math.sqrt(dt)))
        self._last_t = t
        noisy = true_rate_ccw_dps * self._scale + self._bias
        noisy += float(self.rng.normal(0.0, p.white_noise_dps))
        return noisy


class Bno085Heading:
    """BNO085 visto por el firmware actual, que integra una velocidad (gz·dt).

    El chip da el yaw absoluto; aquí se devuelve la velocidad que hace que la
    integración del .ino (dt en ms enteros, zona muerta |gz| < 1 °/s) siga ese
    yaw. El firmware real necesitará el driver SH-2 (pendiente T14).
    """

    def __init__(self, params: BnoParams, rng: np.random.Generator) -> None:
        self.params = params
        self.rng = rng
        self._scale = 1.0 + params.scale_bias + float(rng.normal(0.0, params.scale_error_sigma))
        self._walk = 0.0
        self._yaw_drift_dps = float(os.environ.get("TWIN_YAW_DRIFT_DPS", "0"))
        self._gm = 0.0
        self._yaw_true: float | None = None   # CCW, sin envolver
        self._head_prev: float | None = None
        self._sample: float | None = None
        self._sample_t = -1e9
        self._out = 0.0                       # lo que ya integró el firmware
        self._last_ms: int | None = None
        self._lat = float(os.environ.get("TWIN_BNO_LAT_S") or 0.0)
        self._hist: list[tuple[float, float]] = []

    def read(self, heading_deg: float, t: float) -> float:
        p = self.params
        if self._head_prev is None:
            self._yaw_true = 0.0
        else:
            d = (heading_deg - self._head_prev + 180.0) % 360.0 - 180.0
            self._yaw_true -= d
        self._head_prev = heading_deg
        if t - self._sample_t >= 1.0 / p.update_hz - 1e-9:
            dt = 0.0 if self._sample is None else t - self._sample_t
            if dt > 0.0:
                self._walk += float(self.rng.normal(0.0, p.drift_walk_deg_per_sqrt_s * math.sqrt(dt)))
                self._walk += self._yaw_drift_dps * dt
                a = math.exp(-dt / p.noise_tau_s)
                self._gm = a * self._gm + float(self.rng.normal(0.0, p.noise_deg * math.sqrt(1.0 - a * a)))
            yt = self._yaw_true
            if self._lat > 0.0:   # retardo de fusión: yaw de t - lat (interpolado)
                self._hist.append((t, yt))
                while len(self._hist) > 2 and self._hist[1][0] <= t - self._lat:
                    self._hist.pop(0)
                (t0, y0), (t1, y1) = self._hist[0], self._hist[min(1, len(self._hist) - 1)]
                tq = t - self._lat
                yt = y0 if t1 <= t0 or tq <= t0 else y0 + (y1 - y0) * min(1.0, (tq - t0) / (t1 - t0))
            self._sample = yt * self._scale + self._walk + self._gm
            self._sample_t = t
        ms = int(t * 1000.0)
        if self._last_ms is None:
            self._last_ms = ms
            return 0.0
        dt_fw = (ms - self._last_ms) / 1000.0
        self._last_ms = ms
        if dt_fw <= 0.0:
            return 0.0
        rate = (self._sample - self._out) / dt_fw
        if abs(rate) >= 1.0:
            self._out += rate * dt_fw
        return rate
