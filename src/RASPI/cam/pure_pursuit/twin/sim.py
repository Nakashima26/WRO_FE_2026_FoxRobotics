"""Co-simulación firmware SIL + PPRuntime + física."""

from __future__ import annotations

import contextlib
import json
import copy
import math
import os
import random
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import numpy as np

from pure_pursuit import config as C
from pure_pursuit.bev import BEVTransformer
from pure_pursuit.runtime_nuevo import PPConfig, PPRuntime
from pure_pursuit.twin.camera import CameraModel
from pure_pursuit.twin.firmware.fw import FirmwareSIL, FirmwareSetupError
from pure_pursuit.twin.metrics import compute_metrics, _parse_ack_field, _parse_est
from pure_pursuit.twin.params import TwinParams, max_wheel_deg, physical_motor, wheel_deg_from_servo
from pure_pursuit.twin.pi_link import SimSerialLink
from pure_pursuit.twin.sensors import Bno085Heading, Encoder, Gyro, Pose, ToF, Ultrasonic
from pure_pursuit.twin.battery import BatteryDrive
from pure_pursuit.twin.vehicle import Vehicle
from pure_pursuit.twin.world import OUTER_HALF_MM, World, body_corners, collision, fox_v2_footprint
from pure_pursuit.wro_field import layout_field, randomize
from vision import Vision

_DEFAULT_CALIB = (
    Path(__file__).resolve().parent / "calib" / "bev_calib_main_2026-08-19.npz"
)
_UNARMED_FRAMES = 15
_COLLISION_INTERVAL_S = 0.005
_STUCK_WINDOW_S = 8.0
_STUCK_PROGRESS_MM = 50.0
_STOP_M2 = os.environ.get("TWIN_STOP_M2") == "1"
_STOP_TC = int(os.environ.get("TWIN_STOP_TC") or 0)
_LOG_T = os.environ.get("TWIN_LOG_T") == "1"   # pi.log con "[TWT] t" por cuadro: hora de DMAP/RVSRC como el log real (paridad_runs.py)
REAL_1209_PARAMS = {"steering.servo_center_deg": 81.0, "steering.backlash_deg": 9.0,
                    "steering.table_left": [[0, 0], [15, 8.44], [35, 17.94], [60, 29.54], [90, 53.0]]}
_STOP_EXIT = os.environ.get("TWIN_STOP_EXIT") == "1"   # corta al salir de INICIO (est I -> otro): banco de salida del cajón
_STOPPED_SPEED_MM_S = 15.0
_STOPPED_HOLD_S = 0.5

PRESETS: dict[str, dict[str, Any]] = {
    "baseline": {
        "fw_source": "head",
        "fw_overrides": {"TURNS_PER_RACE": "12", "PARK_MODO": "PARK_NINGUNO"},
        "start": "centro",
    },
    "baseline_park": {
        "fw_source": "head",
        "fw_overrides": {"TURNS_PER_RACE": "12"},
        "start": "cajon",
    },
    "giro_rapido": {
        "fw_source": "worktree",
        "fw_overrides": {
            "TURNS_PER_RACE": "12",
            "GIRO_RAPIDO_MODO": "1",
            # La línea del mapa dobla sola (verde en la boca): el ESP la cuenta.
            "GIRO_PI_CUENTA_DEG": "70.0f",
            # A PWM~155 el hold del mapa suelta tarde: con ventana 55 (grMin=40)
            # se pierde el arco y cae a MANIOBRA en reversa (esquina del cajón).
            "GR_VENTANA_CM": "75",
        },
        "pi_overrides": {
            "CORNER_HINT_TO_ESP": True,
            # Verde en la boca + giro a la derecha: la memoria lo pasa por la
            # izquierda y el giro no sale hasta después.
            "CORNER_EXTERIOR_PASS_ENABLED": True,
            # El verde de la boca cae ~110px por delante de la naranja; con 70
            # se iba a "beyond", prio bajaba a 0 y el giro salía encima.
            "CORNER_EXT_PASS_BAND_PX": 160.0,
            # El bloqueo de 10 frames, con esta mira, come la ventana de
            # 40–95 cm: la lata ya salió y el giro nace pegado a la pared.
            "CORNER_EXT_PASS_TURN_BLOCK_FRAMES": 0,
            # El path abre a 130px y el lookahead es 100: el carro ya está
            # encima de la lata cuando empieza a abrirse, y el cuerpo (65 mm)
            # más la lata (25 mm) no caben en los 70 mm del inflado.
            "CENTERLINE_RAMP_PX": 220,
            "OBS_INFLATE_R": 56,
            # La línea se cortaba en BEV_H/3 (~49 cm) aunque la pared de la
            # esquina ya estaba dibujada arriba. Muestrea hasta ~70 cm.
            "CENTERLINE_TOP_Y": 30,
            # La línea la arma el mapa (lado de paso), no el BEV.
            "DIGITAL_MAP_STEER": True,
            # Outer: hold clásico. Inner/cerrado: más alto = suelta antes
            # (dF<=hold); con 80 la línea se quedaba recta y el carro esperaba
            # aunque el arco cerrado ya estaba dibujado.
            "DIGITAL_MAP_TURN_HOLD_CM": 65.0,
            "DIGITAL_MAP_TURN_HOLD_INNER_CM": 95.0,
            # Recta del cajón: no abrir tanto al hueco magenta (evita llegar
            # a la esquina SW pegado a la exterior → MANIOBRA en reversa).
            "DIGITAL_MAP_PARK_OUTER_MAX_MM": 120.0,
            # Verde en la boca: la esquina la dobla el PP (el ESP la cuenta).
            "DIGITAL_MAP_PP_TURN_CM": 75.0,
        },
        "start": "cajon",
    },
    "mapa": {
        "fw_source": "worktree",
        "fw_overrides": {
            "TURNS_PER_RACE": "12",
            "PARK_MODO": "PARK_NINGUNO",
            "GIRO_RAPIDO_MODO": "1",
        },
        "pi_overrides": {"TRACK_MAP_ENABLED": True, "CORNER_HINT_TO_ESP": True},
        "start": "centro",
    },
}
# Hardware siguiente: encoder de cuadratura en el motor + 4 ToF (L, R, atrás,
# frente). Igual que giro_rapido; el .ino real sigue con FOX_ENCODER/FOX_TOF = 0.
# La Pi no necesita overrides: px/py del ACK ya son la pose (Odometry
# "esp_pose", digital_map) y tL/tR/tB/tF entran al Localizer de track_map
# (TRACK_MAP_SHADOW=True por defecto).
PRESETS["hw_nuevo"] = {
    **PRESETS["giro_rapido"],
    "fw_overrides": dict(PRESETS["giro_rapido"]["fw_overrides"]),
    "fw_defines": {"FOX_ENCODER": "1", "FOX_TOF": "1"},
    # IMU nueva: BNO085 (yaw fusionado en el chip), no el MPU6050.
    "imu": "bno085",
    # Pi 5 medida en carrera (2026-11-09, 14:27 y 14:35, [LINEA] por cuadro): 20.6-23 fps,
    # dt p50 44-49 ms, p90 58-61, igual parada que corriendo (no es la DP: es el cuadro).
    # Antes 0.025 (40 fps, sin medir). PI_FPS se queda en 40 como en carrera.json del
    # carro: las ventanas en frames duran lo mismo que allá (cambiarlo es del carro).
    # 2026-11-11: la cámara por el ISP (Picamera2) + grabber que espera frame nuevo + PROCESS_EVERY 1
    # dejan el loop en ~33 Hz de frames nuevos (parado, 83 °C) -> 0.030. Re-medir en carrera.
    # 12-09: el periodo sale de PI_FPS del código bajo prueba (config/carrera.json), ver Sim.__init__.
    "pi_overrides": {
        **PRESETS["giro_rapido"]["pi_overrides"],
        # La pose del mapa derivaba 150–430 mm (encoder + gyro) sin latas
        # confirmadas que la corrigieran: sonares contra paredes conocidas.
        "DIGITAL_MAP_WALL_FIX": True,
        # Compensación del TWIN, no del carro: con los voladizos del CAD v2 (cola a 5 mm
        # de la madera, wro_field.stall_start_xy) la pared magenta ocupa ~0.25 del cuadro
        # simulado y el umbral real (0.28, calibrado en el carro) no dispara el INICIO.
        # En el carro el umbral se calibra con pick_color.py; aquí no se toca config.py.
        "PARK_PINK_RATIO_MIN": 0.20,
    },
}

# Modo ruta (route_mode.py): hw_nuevo + la vuelta como curva en mm que el ESP
# sigue con su odometría; localización EKF propia (localizer.py), así que las
# correcciones viejas del mapa (pared/lata) van apagadas. Vuelta 1 sin mapa.
PRESETS["ruta"] = {
    **PRESETS["hw_nuevo"],
    "fw_overrides": {**PRESETS["hw_nuevo"]["fw_overrides"], "PARK_MODO": "PARK_NINGUNO", "MOTOR_MAX": "155"},
    "pi_overrides": {
        **PRESETS["hw_nuevo"]["pi_overrides"],
        "ROUTE_FOLLOW": True,
        "RACING_LINE": "",
        "DIGITAL_MAP_WALL_FIX": False,
        "DIGITAL_MAP_SIGN_PULL": False,
    },
}

# Modo ruta + perfil por curvatura: rectas hasta 255, curvas al tope de hoy (155).
PRESETS["ruta_perfil"] = {
    **PRESETS["ruta"],
    "fw_overrides": {**PRESETS["ruta"]["fw_overrides"], "RUTA_PWM_MAX": "255",
                     "TERMINANDO_MS": "0"},
    "pi_overrides": {**PRESETS["ruta"]["pi_overrides"], "ROUTE_PROFILE": True},
}


@dataclass
class RunResult:
    metrics: dict[str, Any]
    trace: list[dict[str, Any]]
    field: Any
    camera_report: dict[str, Any] | None = None
    wall_time_s: float = 0.0
    stop_reason: str = ""


@dataclass
class SimFrameView:
    t: float
    field: Any
    vehicle: Vehicle
    frame_result: Any
    fw_debug_tail: str
    est: str | None
    tc: int | None


def resolve_preset(
    name: str | None,
    *,
    fw_source: str | None = None,
    fw_overrides: dict[str, str] | None = None,
    fw_defines: dict[str, str] | None = None,
    pi_overrides: dict[str, Any] | None = None,
    start: str | None = None,
) -> dict[str, Any]:
    if name:
        if name not in PRESETS:
            raise ValueError(f"preset desconocido: {name}")
        base = dict(PRESETS[name])
    else:
        base = {"fw_source": "worktree", "start": start or "centro"}
    if fw_source is not None:
        base["fw_source"] = fw_source
    if fw_overrides:
        base["fw_overrides"] = {**base.get("fw_overrides", {}), **fw_overrides}
    if fw_defines:
        base["fw_defines"] = {**base.get("fw_defines", {}), **fw_defines}
    if pi_overrides:
        base["pi_overrides"] = {**base.get("pi_overrides", {}), **pi_overrides}
    if start is not None:
        base["start"] = start
    return base


# Verdad del campo que el twin le puede inyectar al mapa digital (el carro real
# no la tiene: el sentido sale del dir= del ACK y la recta del cajón es el
# marco del mapa, ver config.DIGITAL_MAP_*).
_MAP_TRUTH_KEYS = {
    "parking": ("DIGITAL_MAP_PARKING", "parking_section"),
    "direction": ("DIGITAL_MAP_DIRECTION", "direction"),
}
_OFF = ("", "0", "false", "no", "off", "none")
_ON = ("1", "true", "yes", "on", "all")


def map_truth_keys(spec: Any) -> tuple[str, ...]:
    """Qué verdad se inyecta: True/False, o "0"/"1"/"parking,direction"."""
    if spec is None or spec is True:
        return tuple(_MAP_TRUTH_KEYS)
    if spec is False:
        return ()
    s = str(spec).strip().lower()
    if s in _OFF:
        return ()
    if s in _ON:
        return tuple(_MAP_TRUTH_KEYS)
    keys = tuple(k.strip() for k in s.split(",") if k.strip())
    bad = [k for k in keys if k not in _MAP_TRUTH_KEYS]
    if bad:
        raise ValueError(f"DIGITAL_MAP_INJECT_TRUTH: claves desconocidas {bad}")
    return keys


def _sign_from_hit(field, hit: str):
    """Señal del campo que nombra world.collision ("señal Red S/T2"), o None."""
    if not hit.startswith("señal "):
        return None
    try:
        _w, color, where = hit.split(" ", 2)
        section, seat = where.split("/")
    except ValueError:
        return None
    for s in field.signs:
        if s.color == color and s.section == section and s.seat == seat:
            return s
    return None


def _pose_at(history: "deque[tuple[float, float, float, float]]", t: float) -> tuple[float, float, float]:
    native_pose = getattr(history, "pose_at", None)
    if native_pose is not None:
        return native_pose(t)
    if not history:
        return 0.0, 0.0, 0.0
    if t <= history[0][0]:
        return history[0][1], history[0][2], history[0][3]
    if t >= history[-1][0]:
        return history[-1][1], history[-1][2], history[-1][3]
    # t_cam = t_k - cam_latency_s cae a pocos ms del final de history (hasta
    # 20 s de ventana): recorrer desde el final encuentra el intervalo en un
    # puñado de pasos en vez de barrer miles de entradas viejas. Mismo
    # resultado bit a bit (ver nota de empate en el PR): intervalos
    # consecutivos comparten el punto en el límite, así que da igual desde
    # qué lado se llegue.
    entries = reversed(history)
    t1, x1, y1, h1 = next(entries)
    for t0, x0, y0, h0 in entries:
        if t0 <= t <= t1:
            u = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            return (
                x0 + u * (x1 - x0),
                y0 + u * (y1 - y0),
                h0 + u * (h1 - h0),
            )
        t1, x1, y1, h1 = t0, x0, y0, h0
    return history[-1][1], history[-1][2], history[-1][3]


def _seed_pi(runtime, field, rs) -> None:
    """Pi a mitad de carrera (ruta_seed): mapa con las señales del campo y la pose del
    localizador grabada; RouteMode con el avance del cajón ya resuelto. El 1er ACK
    (odometría sembrada en el ESP) no mueve la pose: _odom_last ya es esa odometría."""
    from pure_pursuit.route_mode import RouteMode
    from pure_pursuit.wro_field import _heading, w_axis
    dm, e = runtime.digital, rs["esp"]
    x, y, hd = rs["loc"]
    for s in field.signs:
        dm.confirmed[(s.section, s.seat)] = s.color
    dm.park_w = rs["park_w"]
    dm._deferred = None
    dm._odom0 = dm._odom_last = (float(e["px"]), float(e["py"]))
    dm._dr_xy, dm._pose_fix, dm.pose_xy = (x, y), (0.0, 0.0), (x, y)
    dm._yaw_fix = ((hd + e["yaw"] - _heading(dm.parking, dm.direction) + 180.0) % 360.0) - 180.0
    dm.heading = dm._view_heading = hd
    rm = RouteMode()
    rm.fixed, rm.fix, rm.park_w = True, None, rs["park_w"]
    rm.shift = rm.route_shift = rm.esp_shift = rm.upload_shift = rs["shift"]
    rm.axis = w_axis(dm.parking)
    runtime._rmode = rm


def _record_seed(rec, runtime, field, veh, tc, est, log_dir, seed, t, link, history) -> None:
    """Graba ruta_seed.json (una vez) al salir del giro 12 con el carro ya recto: lo que
    _seed_pi y silRutaSeed necesitan para arrancar ahí (preset + FOX_RUTA_SEED)."""
    from pure_pursuit.wro_field import _heading
    if rec.get("done") or tc is None or tc < 12:
        return
    ack = getattr(runtime, "_prev_ack", None) or ""
    if "od12" not in rec:
        od = _parse_ack_field(ack, "od")
        if od is not None:
            rec["od12"] = float(od)
        return
    rm = getattr(runtime, "_rmode", None)
    if est not in ("S", "C") or rm is None or rm.loc is None or rm.loc.odom is None or not rm.fixed:
        return
    lane = _heading(field.parking_section, field.direction)
    if abs((veh.heading_deg - lane + 180.0) % 360.0 - 180.0) > 8.0:
        return
    vals = {k: _parse_ack_field(ack, k) for k in ("px", "py", "yaw", "ang", "od")}
    if any(v is None for v in vals.values()):
        return
    t_done = link.ack_times.get(ack)
    if t_done is None:
        return
    # La odometría del ACK es de cuando el ESP lo empezó a mandar (~150 ms antes de este frame
    # al salir del giro: 9° y 60 mm): la verdad se toma de ese instante.
    t_odo = (t_done - len(ack) * 86.8) / 1e6
    tx, ty, th = _pose_at(history, t_odo)
    # Solo con el carro ya estable: si aún gira o el Localizer no convergió, el arranque sembrado
    # sale con 50-80 mm / 10° de error y choca donde la carrera completa no (s9, s21, s35, s38).
    lx, ly, lh = rm.loc.pose()
    if (abs((veh.heading_deg - th + 180.0) % 360.0 - 180.0) > 2.0 or math.hypot(lx - tx, ly - ty) > 50.0
            or abs((lh - th + 180.0) % 360.0 - 180.0) > 5.0):
        return
    px, py, yaw = rm.loc.odom
    rec.update(done=True)
    data = {"seed": seed, "t": round(t, 3), "od12": rec["od12"],
            "direction": field.direction, "parking": field.parking_section,
            "true": [tx, ty, th % 360.0], "t_odo": round(t_odo, 3), "v_mm_s": veh.v,
            "esp": {"px": px, "py": py, "yaw": yaw, "ang": float(vals["ang"]), "od": float(vals["od"])},
            "loc": list(rm.loc.pose()), "shift": rm.shift, "park_w": rm.park_w}
    (Path(log_dir) / "ruta_seed.json").write_text(json.dumps(data), encoding="utf-8")
    print(f"[twin] ruta_seed grabado tc={tc} t={t:.2f}", flush=True)


class Sim:
    def __init__(
        self,
        seed: int,
        start: str | None = None,
        *,
        preset: str | None = None,
        fw_source: str | None = None,
        fw_overrides: dict[str, str] | None = None,
        fw_defines: dict[str, str] | None = None,
        pi_overrides: dict[str, Any] | None = None,
        calib_npz: Path | str | None = _DEFAULT_CALIB,
        params: TwinParams | None = None,
        max_time_s: float = 180.0,
        pi_period_s: float | None = None,
        cam_latency_s: float | None = None,
        log_dir: Path | str | None = None,
        knock_signs: bool = False,
        speed_scale: float = 1.0,
        field: Any = None,
        fw_params: dict[str, float] | None = None,
        ignore_collisions: tuple[str, ...] = (),
        inject_map_truth: Any = None,
        park_pos: Any = None,
        ruta_seed: dict[str, Any] | None = None,
        surprise: tuple[int, int] | None = None,
        battery: BatteryDrive | None = None,
    ) -> None:
        # Tocar una lata termina la corrida, igual que una pared. knock_signs
        # solo sirve para medir el resto de la vuelta con la lata ya derribada.
        self.knock_signs = knock_signs
        # Causas que no detienen la corrida (p. ej. "pared exterior" en el
        # harness de estacionamiento); se registran en metrics["ignored_contacts"].
        self.ignore_collisions = tuple(ignore_collisions)
        # Escenario armado a mano (p. ej. twin/prepark.py) en vez del sorteo, y
        # parámetros SIL de arranque (sil_set_param) para el firmware.
        self.field_override = field
        self.surprise = surprise
        self.fw_params = dict(fw_params or {})
        # TWIN_FW_PARAMS="serial2_us_per_char=10.85,serial_us_per_char=10.85" (p. ej. otro baud)
        for kv in filter(None, os.environ.get("TWIN_FW_PARAMS", "").split(",")):
            k, v = kv.split("=")
            self.fw_params[k.strip()] = float(v)
        # Arranque a mitad de carrera en modo ruta (ruta_seed.json que graba una carrera
        # completa al salir del giro 12): argumento > env FOX_RUTA_SEED=<dir con s<seed>/>.
        if ruta_seed is None and os.environ.get("FOX_RUTA_SEED"):
            ruta_seed = json.loads((Path(os.environ["FOX_RUTA_SEED"]) / f"s{seed}" / "ruta_seed.json").read_text())
        self.ruta_seed = ruta_seed
        if ruta_seed:
            e = ruta_seed["esp"]
            self.fw_params.update({"rp_on": 1.0, "rp_x": e["px"], "rp_y": e["py"], "rp_yaw": e["yaw"],
                                   "rp_ang": e["ang"], "rp_od": e["od"], "rp_od12": ruta_seed["od12"],
                                   "rp_izq": 1.0 if ruta_seed["direction"] == "CCW" else 0.0})
        cfg = resolve_preset(
            preset,
            fw_source=fw_source,
            fw_overrides=fw_overrides,
            fw_defines=fw_defines,
            pi_overrides=pi_overrides,
            start=start,
        )
        self.seed = seed
        self.start = cfg.get("start", start)
        self.fw_source = cfg.get("fw_source", "worktree")
        self.fw_overrides = dict(cfg.get("fw_overrides", {}))
        self.fw_defines = dict(cfg.get("fw_defines", {}))
        self.pi_overrides = dict(cfg.get("pi_overrides", {}))
        self.imu = cfg.get("imu", "mpu6050")
        # Verdad inyectada al mapa digital: argumento > env
        # DIGITAL_MAP_INJECT_TRUTH > preset "inject_map_truth" > todo (como antes).
        spec = inject_map_truth
        if spec is None:
            spec = os.environ.get("DIGITAL_MAP_INJECT_TRUTH")
        if spec is None:
            spec = cfg.get("inject_map_truth", True)
        self.inject_map_truth = map_truth_keys(spec)
        # Dónde va el cajón en la recta (wro_field.park_w_of): argumento > env
        # FOX_PARK_POS > preset "park_pos" > fijo (w=1000, el programa oficial).
        # La Pi NO lo recibe: lo tiene que descubrir (route_mode, arranque ciego).
        if park_pos is None:
            park_pos = os.environ.get("FOX_PARK_POS") or cfg.get("park_pos")
        self.park_pos = park_pos
        self.params = params or TwinParams()
        # TWIN_PARAMS='{"tof.noise_sigma_mm": 15}': calibración contra corridas reales sin tocar params.py.
        # TWIN_REAL_1209=1: dirección ajustada a los ACK reales 1109-1121 (paridad.noindex/fitsteer.py: juego total ~14-16 u de servo,
        # tau 0.06-0.10 s, centro 81, izq/der 0.87); el gemelo da lo mismo con media holgura 9, centro 81 e izquierda x0.94. TWIN_PARAMS manda encima.
        over = dict(REAL_1209_PARAMS) if os.environ.get("TWIN_REAL_1209") == "1" else {}
        over.update(json.loads(os.environ.get("TWIN_PARAMS") or "{}"))
        for key, val in over.items():
            grp, name = key.split(".")
            obj = getattr(self.params, grp)
            if not hasattr(obj, name):
                raise KeyError(f"TWIN_PARAMS: {key} no existe")
            setattr(obj, name, type(getattr(obj, name))(val) if not isinstance(getattr(obj, name), tuple) else tuple(tuple(x) if isinstance(x, list) else x for x in val))
        esp_loop_ms = os.environ.get("TWIN_ESP_LOOP_MS", "").strip()
        if not esp_loop_ms:
            # Hardware actual: sin servoFlush el ledcWrite del servo deja el loop real en ~40 ms; con servoFlush ~8 ms (12-09).
            from pure_pursuit.twin.firmware.build import load_ino_text
            esp_loop_ms = "8" if "servoFlush" in load_ino_text(cfg.get("fw_source", "worktree")) else "40"
        self.esp_loop_us = None
        if esp_loop_ms.lower() not in ("", "none"):
            period_ms = float(esp_loop_ms)
            if not math.isfinite(period_ms) or period_ms < 0.001:
                raise ValueError("TWIN_ESP_LOOP_MS debe ser al menos 0.001 ms")
            self.esp_loop_us = round(period_ms * 1000)
        self.battery = battery
        self.battery_voltage_v = float(os.environ.get("TWIN_VBAT") or 12.0)
        pack_resistance = os.environ.get("TWIN_BATTERY_RESISTANCE_OHM")
        if self.battery is None and pack_resistance is not None:
            self.battery = BatteryDrive(open_voltage_v=self.battery_voltage_v,
                                        pack_resistance_ohm=float(pack_resistance))
        # Relación de engranes (estudio): TWIN_SPEED_SCALE escala mm/s por PWM y
        # TWIN_TAU_SCALE la constante de tiempo de arranque (menos torque = más lento).
        speed_scale = float(os.environ.get("TWIN_SPEED_SCALE", speed_scale))
        self.speed_scale = speed_scale
        if speed_scale != 1.0:
            self.params.motor.k_mm_s_per_pwm *= speed_scale
            self.params.motor.k_rev_mm_s_per_pwm *= speed_scale
        # TWIN_ENC_SCALE: cuentas reales por mm = scale × las del firmware (odometría que lee scale× la
        # distancia). El carro real llegó a ~20 cm de deriva en 2 esquinas (2026-11-09); con 1.0 el gemelo
        # no prueba la corrección del localizador.
        enc_scale = float(os.environ.get("TWIN_ENC_SCALE", 1.0))
        if enc_scale != 1.0:
            self.params.encoder.counts_per_mm *= enc_scale
        tau_scale = float(os.environ.get("TWIN_TAU_SCALE", 1.0))
        if tau_scale != 1.0:
            self.params.motor.tau_drive_s *= tau_scale
        # Motor de hoja de datos (estudio): TWIN_MOTOR=fisico reemplaza k/pwm0/tau y pone tope de aceleración.
        self.motor_fisico: dict[str, float] | None = None
        if os.environ.get("TWIN_MOTOR") == "fisico":
            env_kw = {"mass_kg": "TWIN_MASS_KG", "gear": "TWIN_GEAR", "mu": "TWIN_MU", "v_batt": "TWIN_VBATT"}
            kw = {k: float(os.environ[e]) for k, e in env_kw.items() if e in os.environ}
            self.motor_fisico = physical_motor(**kw)
            for key, val in self.motor_fisico.items():
                setattr(self.params.motor, key, val)
        self.max_time_s = max_time_s
        if pi_period_s is None and os.environ.get("TWIN_PERIOD"):
            pi_period_s = float(os.environ["TWIN_PERIOD"])
        if pi_period_s is None:
            # Hardware actual: el cuadro de la Pi va a PI_FPS del código bajo prueba (57-60 fps 12-09), no un 30 ms fijo.
            fps = float((cfg.get("pi_overrides") or {}).get("PI_FPS", C.PI_FPS))
            pi_period_s = cfg.get("pi_period_s", 1.0 / fps)
        self.pi_period_s = pi_period_s
        self.cam_latency_s = cam_latency_s if cam_latency_s is not None else self.params.timing.cam_latency_s
        self.log_dir = Path(log_dir) if log_dir else None
        self.calib_npz = None if calib_npz is None else Path(calib_npz)
        self.camera_report: dict[str, Any] | None = None

    def run(
        self,
        frame_callback: Callable[[SimFrameView], bool] | None = None,
    ) -> RunResult:
        t_wall0 = time.perf_counter()
        # Antes de armar la homografía: BEV_H y ROBOT_BEV_Y se leen ahí.
        saved_cfg: dict[str, Any] = {}
        for k, v in self.pi_overrides.items():
            if hasattr(C, k):
                saved_cfg[k] = getattr(C, k)
                setattr(C, k, v)
        # TWIN_NOISE_SEED: otra realización del ruido de sensores con la misma pista (sin la variable = igual que antes).
        _ns = os.environ.get("TWIN_NOISE_SEED")
        rng = np.random.default_rng(self.seed if _ns is None else [self.seed, int(_ns)])
        # Generador aparte para la vibración de la cámara: no corre el ruido de los demás sensores.
        cam_rng = np.random.default_rng([self.seed, 0 if _ns is None else int(_ns), 7])
        cam_jitter = float(os.environ.get("TWIN_CAM_JITTER_MM", self.params.camera.jitter_mm))
        cam_jit_tau = float(os.environ.get("TWIN_CAM_JITTER_TAU_S", self.params.camera.jitter_tau_s))
        # Cámara real (orillas318/321): cuadros barridos en las curvas y con grano. TWIN_CAM_EXPOSURE_S = exposición
        # (desenfoque por movimiento, 3 renders a lo largo de ella); TWIN_CAM_NOISE = sigma del grano (niveles 0-255).
        cam_exp = float(os.environ.get("TWIN_CAM_EXPOSURE_S") or 0.0)
        cam_noise = float(os.environ.get("TWIN_CAM_NOISE") or 0.0)
        # TWIN_CAM_WARP="k1,dy[,dy_sd]": residuo de lente/montaje que la calibración de la Pi no conoce (12-09, votos reales
        # 1109-1121: error de rango +111 mm a 1.1-1.4 m y +313 a >1.4 m, p75 233 mm a 28-35° del eje; el gemelo, que dibuja con
        # la misma lente que la Pi deshace, daba -59 y 99). k1 radial (r normalizado a media anchura), dy px hacia arriba, dy_sd por cuadro,
        # roll grados de giro sobre el eje óptico (real: un lado sale +176/+234 mm más lejos a >1.1 m y el otro -35/-103 = cámara girada).
        # Opt-in aparte de TWIN_REAL_1209: "0,3,2,2" reproduce los votos reales por lado, pero a 6 ruidos no sube la paridad (4/12 vs 6/12).
        cam_warp = [float(x) for x in os.environ["TWIN_CAM_WARP"].split(",")] if os.environ.get("TWIN_CAM_WARP") else None
        cam_warp_maps = None
        cam_sjit = float(os.environ.get("TWIN_CAM_SIGN_JITTER_MM") or 0.0)
        cam_jit = np.zeros(2)
        sim_clk = None
        if os.environ.get("TWIN_RELOJ_SIM") == "1":
            # La Pi real mide con time.monotonic() a ritmo real; la del gemelo corre ~10x más rápido que el tiempo simulado
            # y la rampa de pose al ESP (150 mm/s), la compuerta de giro del localizador y los topes con retención iban a ~1/10.
            # Todo time.* de route_mode y localizer pasa a leer el reloj simulado.
            import types as _types
            from .. import localizer as _lc, route_mode as _rm
            sim_clk = [0.0]
            _shim = _types.SimpleNamespace(**{k: getattr(time, k) for k in dir(time) if not k.startswith("_")})
            _shim.monotonic = lambda: sim_clk[0]
            _rm.time = _lc.time = _shim
        orc_mode = os.environ.get("TWIN_ORACULO", "")   # "1" = sin cámara; "collect" = mide oráculo vs detect_on
        oracle = orc_log = None
        field = self.field_override if self.field_override is not None else randomize(self.seed, start=self.start, park_pos=self.park_pos)
        if self.field_override is None and os.environ.get("TWIN_LAYOUT"):
            field = layout_field(os.environ["TWIN_LAYOUT"], start=self.start)  # pista de una corrida real; la semilla solo cambia el ruido
        try:
            surprise = self.surprise
            if surprise is None and os.environ.get("TWIN_SURPRISE_SEAT"):   # "N/T3:150" sobre TWIN_LAYOUT (corrida real con sorpresa)
                seat, h = os.environ["TWIN_SURPRISE_SEAT"].split(":")
                surprise = (next(i for i, s in enumerate(field.signs) if f"{s.section}/{s.seat}" == seat), int(h))
            if surprise is not None:
                from ..wro_field import with_surprise
                field = with_surprise(field, *surprise)
            if any(s.original_color is not None for s in field.signs) and not C.SURPRISE_RULE:
                raise ValueError("Campo sorpresa requiere pi_overrides={SURPRISE_RULE: True}")
            if C.SURPRISE_RULE and getattr(C, "ROUTE_SEAT_ROI", False):
                raise ValueError("Regla sorpresa no admite ROI de color sin clasificar altura")
        except ValueError:
            for key, value in saved_cfg.items():
                setattr(C, key, value)
            raise
        if self.ruta_seed:
            field.start_x, field.start_y, field.start_heading = self.ruta_seed["true"]
        seed_rec = {} if self.log_dir and not self.ruta_seed and getattr(C, "ROUTE_FOLLOW", False) else None
        for key in self.inject_map_truth:
            k, attr = _MAP_TRUTH_KEYS[key]
            if k not in saved_cfg and hasattr(C, k):
                saved_cfg[k] = getattr(C, k)
            setattr(C, k, getattr(field, attr))
        if len(self.inject_map_truth) < len(_MAP_TRUTH_KEYS):
            print(f"[twin] mapa digital: verdad inyectada {self.inject_map_truth or 'ninguna'}"
                  f" (campo {field.parking_section}/{field.direction})", flush=True)
        from .surprise import SurpriseJudge
        special = next((s for s in field.signs if s.original_color is not None), None)
        surprise_judge = SurpriseJudge(special, field.direction) if special is not None else None
        world = World(field)
        vehicle_cls = Vehicle
        if self.battery is None and os.environ.get("FOX_TWIN_PHYSICS", "native") != "python" and not os.environ.get("TWIN_REV_BACKLASH_DEG"):
            from .native_vehicle import NativeVehicle
            from ..native import get_lib
            if get_lib() is not None:
                vehicle_cls = NativeVehicle
        veh = vehicle_cls(
            self.params,
            field.start_x,
            field.start_y,
            field.start_heading,
            battery=self.battery,
        )
        if self.battery is not None:
            self.battery.reset()
        enc = Encoder(self.params.encoder, rng)
        gyro = Gyro(self.params.gyro, rng)
        bno = Bno085Heading(self.params.bno, rng) if self.imu == "bno085" else None
        sonar = Ultrasonic(self.params.ultrasonic, rng)
        tof = ToF(self.params.tof, rng)
        w_max = max_wheel_deg(self.params.steering)

        cam, bev, bev_err, calib_report = CameraModel.twin_camera_and_bev(self.params)
        self.camera_report = {
            "tilt_deg": cam.params.tilt_deg,
            "hfov_deg": cam.params.hfov_deg,
            "height_mm": cam.params.height_mm,
            "forward_from_rear_axle_mm": cam.params.forward_from_rear_axle_mm,
            "bev_fit_err_px": bev_err,
        }
        if calib_report is not None:
            self.camera_report["from_calib"] = True
        print(
            f"[CAM] tilt={cam.params.tilt_deg:.1f}° "
            f"hfov={cam.params.hfov_deg:.1f}° "
            f"h={cam.params.height_mm:.0f}mm "
            f"adelante={cam.params.forward_from_rear_axle_mm:.0f}mm "
            f"bev_err={bev_err:.2f}px "
            f"bev={'npz' if calib_report else 'sintética'} "
            f"lente={'equidistante' if cam.params.equidistant else 'pinhole'} "
            f"bev={C.BEV_W}x{C.BEV_H} robot_y={C.ROBOT_BEV_Y} "
            f"vel x{self.speed_scale:.2f}"
            + (f" motor fisico k={self.motor_fisico['k_mm_s_per_pwm']:.2f}"
               f" pwm0={self.motor_fisico['pwm0']:.0f}"
               f" tau={self.motor_fisico['tau_drive_s']:.3f}" if self.motor_fisico else ""),
            flush=True,
        )

        if orc_mode in ("1", "collect"):
            from .oracle import Oracle
            oracle = Oracle(cam, bev, rng=np.random.default_rng([self.seed, 0 if _ns is None else int(_ns), 11]),
                            noise=None if orc_mode == "collect" else None)
            if orc_mode == "collect":
                orc_log = open(os.environ["TWIN_ORACULO_LOG"].replace("{seed}", str(self.seed)), "w")
        fw = FirmwareSIL(
            overrides=self.fw_overrides,
            defines=self.fw_defines,
            source=self.fw_source,
        )
        for k, v in self.fw_params.items():
            fw.set_param(k, float(v))
        fw.set_param("battery_voltage_v", self.battery_voltage_v if self.battery is None
                     else self.battery.terminal_voltage_v)
        # Error longitudinal del prior recibido por el ESP. Campo, pose inicial
        # y observaciones conservan su geometría. Positivo = cajón antes del prior.
        prior_setting = os.environ.get("TWIN_PARK_PRIOR_ERR_MM", "").strip().lower()
        if prior_setting == "real":
            # Caras proyectadas desde ToF en orillas257–265. Solo un dato CW.
            samples = (67,) if field.direction == "CW" else (89, 94, 44, 21, 93, 52)
            prior_error = random.Random(f"{self.seed}-park-prior").choice(samples)
        else:
            prior_error = int(prior_setting or 0)
        if prior_error:
            print(f"[twin] prior cajón {field.direction}: pka +{prior_error} mm", flush=True)
        link = SimSerialLink(fw, park_prior_error_mm=prior_error)

        # deque(maxlen=...) descarta el extremo viejo en O(1); con list +
        # pop(0) cada descarte movía hasta 20000 punteros (memmove) y era el
        # mayor hotspot medido en profile (~31 s de 234 s con cProfile en una
        # carrera de 89 s simulados: 549729 llamadas a list.pop).
        history: "deque[tuple[float, float, float, float]]" = deque(maxlen=20000)
        last_yaw_rate = 0.0
        last_ds = 0.0
        last_coll_check = 0.0
        trace: list[dict[str, Any]] = []
        last_trace_t = -1.0
        collision_cause: str | None = None
        collision_t: float | None = None
        sign_contacts: list[dict[str, Any]] = []
        ignored_contacts: dict[str, dict[str, Any]] = {}
        stop_reason = "max_time"
        armed_t: float | None = None
        fw_debug = ""
        stopped_since: float | None = None
        progress_anchor_t = 0.0
        progress_anchor_xy = (veh.x, veh.y)
        progress_anchor_hd = veh.heading_deg
        terminado_seen = False
        exit_seen = False

        def _t_s() -> float:
            return fw.now_us / 1e6

        trace_localizer = os.environ.get("TWIN_TRACE_LOC") == "1"

        def _log_trace(extra: dict[str, Any]) -> None:
            nonlocal last_trace_t
            t = _t_s()
            if t - last_trace_t < 0.04 and not extra.get("pi_frame"):
                return
            last_trace_t = t
            row = {
                "t": t,
                "x": veh.x,
                "y": veh.y,
                "heading": veh.heading_deg,
                "ds_mm": last_ds,
                "est": extra.get("est"),
                "ack": extra.get("ack", ""),
                "motor_pwm": fw.motor_pwm(),
                "motor_dir": fw.motor_dir(),
                "servo": fw.servo_angle(),
                "speed_mm_s": abs(veh.v),
            }
            if self.battery is not None:
                row["pack_voltage_v"] = self.battery.terminal_voltage_v
                row["pack_current_a"] = self.battery.pack_current_a
            if C.LOC_MANEUVER_VIEW:
                route = getattr(runtime, "_rmode", None)
                loc = route.maneuver_loc if route is not None else None
                if loc is not None:
                    tx, ty, th = loc.transform()
                    row.update(view_tx=tx, view_ty=ty, view_th=th, view_fused=loc.n_used)
            if trace_localizer and extra.get("pi_frame") and armed:
                route = getattr(runtime, "_rmode", None)
                if route is not None and route.loc is not None and route.loc.odom is not None:
                    x, y, heading = route.loc.pose(extra["ack"])
                    row.update(loc_x=x, loc_y=y, loc_heading=heading, loc_fixed=route.fixed)
            row.update(extra)
            trace.append(row)

        # Locales para advance (~566k llamadas por corrida).
        veh_substep, enc_update = veh._integrate_substep, enc.update
        hist_append = history.append
        advance_clock, advance_actuators = fw.enable_advance_snapshot()
        st_params = self.params.steering
        # NativeVehicle: leer el arreglo de estado directo (índices de native_vehicle._FIELDS)
        # en vez de 6 properties por sub-paso.
        vs = veh.__dict__.get("_state")

        def advance(us: int) -> None:
            nonlocal last_yaw_rate, last_ds, last_coll_check, collision_cause, collision_t, stop_reason, world
            dt_total = us / 1e6
            remaining = dt_total
            # Firmware is suspended throughout this callback: actuator outputs
            # and SIL time stay constant across its physics substeps.
            servo_cmd, pwm_cmd, direction_cmd = advance_actuators
            t = advance_clock[0] / 1e6
            while remaining > 1e-12:
                sub = min(remaining, 0.001)
                remaining -= sub
                # = veh.step(sub, ...) con sub <= 1 ms (un solo sub-paso), sin StepInfo.
                if vs is None:
                    h0, v0 = veh.heading_deg, veh.v
                    veh_substep(sub, servo_cmd, pwm_cmd, direction_cmd)
                    x, y, h, v, v_wheel, wheel = (veh.x, veh.y, veh.heading_deg, veh.v,
                                                  veh.v_wheel, veh.last_wheel_deg)
                else:
                    h0, v0 = vs[2], vs[3]
                    veh_substep(sub, servo_cmd, pwm_cmd, direction_cmd)
                    x, y, h, v, v_wheel, wheel = vs[0], vs[1], vs[2], vs[3], vs[6], vs[9]
                last_ds = 0.0 + v * sub
                last_yaw_rate = -(h - h0) / sub
                # El encoder cuenta la llanta: frenando con la llanta bloqueada no ve lo que patina.
                enc_update(v_wheel * sub, wheel, (v - v0) / sub, w_max, v_wheel)
                hist_append((t, x, y, h))
                if t - last_coll_check >= _COLLISION_INTERVAL_S:
                    last_coll_check = t
                    check_collision(t)

        footprint = None
        # Huella del CAD (morro de 45 mm, puntas de llanta ±56): el rectángulo 125 ancho hacía chocar 48/48 al salir del cajón.
        if os.environ.get("TWIN_FOX_V2_FOOTPRINT", "1" if os.environ.get("TWIN_PARK_REAL") == "1" else "0") == "1":
            body = self.params.vehicle
            footprint = fox_v2_footprint(body.length_mm, body.width_mm,
                                         body.rear_overhang_mm, body.wheelbase_mm)

        def check_collision(t):
            nonlocal collision_cause, collision_t, stop_reason, world
            hit = collision(
                world,
                veh.x,
                veh.y,
                veh.heading_deg,
                self.params.vehicle.length_mm,
                self.params.vehicle.width_mm,
                self.params.vehicle.rear_overhang_mm,
                ignore=self.ignore_collisions, footprint=footprint,
            )
            if self.ignore_collisions and collision_cause is None:
                for cause in self.ignore_collisions:
                    if cause not in ignored_contacts and collision(
                            world, veh.x, veh.y, veh.heading_deg,
                            self.params.vehicle.length_mm, self.params.vehicle.width_mm,
                            self.params.vehicle.rear_overhang_mm,
                            ignore=tuple(c for c in self.ignore_collisions if c != cause),
                            footprint=footprint,
                    ) == cause:
                        ignored_contacts[cause] = {"t": round(t, 3), "cause": cause}
                if "pared exterior" in ignored_contacts:
                    pen = max(max(abs(cx), abs(cy)) - OUTER_HALF_MM for cx, cy in body_corners(
                        veh.x, veh.y, veh.heading_deg, self.params.vehicle.length_mm,
                        self.params.vehicle.width_mm, self.params.vehicle.rear_overhang_mm,
                        footprint=footprint))
                    c = ignored_contacts["pared exterior"]
                    c["max_mm"] = round(max(c.get("max_mm", 0.0), pen), 1)
            if hit and collision_cause is None:
                touched = _sign_from_hit(field, hit) if self.knock_signs else None
                if touched is not None:
                    field.signs.remove(touched)
                    world = World(field)
                    sign_contacts.append({
                        "t": round(t, 3), "sign": hit,
                        "x": round(veh.x), "y": round(veh.y),
                        "heading": round(veh.heading_deg, 1),
                    })
                else:
                    collision_cause = hit
                    collision_t = t
                    stop_reason = "collision"

        def tof_pose() -> Pose:
            # Most firmware reads reuse the ToF sample. Avoid constructing a
            # pose (and reading native vehicle fields) until a new one is due.
            return Pose(veh.x, veh.y, veh.heading_deg)

        fw.set_callbacks(
            advance=advance,
            sonar=lambda sid: sonar.echo_us(
                sid, world, Pose(veh.x, veh.y, veh.heading_deg)
            ),
            gyro=(lambda: bno.read(veh.heading_deg, _t_s())) if bno is not None
            else (lambda: gyro.read(last_yaw_rate, _t_s())),
            encoder=lambda: enc.count,
            tof=lambda idx: tof.read_mm(
                idx, world, tof_pose, _t_s()
            ),
        )

        def refresh_history():
            if vs is not None:
                history.refresh()

        if vs is not None:
            def sync_native():
                nonlocal last_ds, last_yaw_rate
                last_ds, last_yaw_rate = native_encoder[2], native_encoder[3]
                enc._frac, enc.count = native_encoder[0], int(native_encoder[1])

            def native_collision(_us):
                check_collision(_t_s())

            native_encoder = fw.enable_native_vehicle(
                veh, enc, w_max, native_collision, sync_native)
            history = fw.history_view()
            # Sensor callbacks read the shared vehicle directly. Only the gyro
            # rate and encoder accumulator need their native scalar slots.
            fw.set_callbacks(
                advance=advance,
                sonar=lambda sid: sonar.echo_us(sid, world, tof_pose()),
                gyro=(lambda: bno.read(veh.heading_deg, _t_s())) if bno is not None
                else (lambda: gyro.read(native_encoder[3], _t_s())),
                encoder=lambda: int(native_encoder[1]),
                tof=lambda idx: tof.read_mm(idx, world, tof_pose, _t_s()),
            )

        stdout_cm = contextlib.nullcontext()
        log_file = None
        if self.log_dir:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            log_file = open(self.log_dir / "pi.log", "w", encoding="utf-8")
            stdout_cm = contextlib.redirect_stdout(log_file)

        runtime: PPRuntime | None = None
        try:
            with stdout_cm:
                runtime = PPRuntime(
                    PPConfig(show_window=False, calib_path=self.calib_npz),
                    vision=Vision(open_cam=False),
                    serial_link=link,
                    bev=bev,
                )
                if getattr(C, "DIGITAL_MAP_SEED_CONFIRMED", False):
                    for s in field.signs:
                        runtime.digital.confirmed[(s.section, s.seat)] = s.driving_color
                    print(
                        f"[twin] mapa: {len(runtime.digital.confirmed)} asientos "
                        f"sembrados (camino conocido)",
                        flush=True,
                    )
                freeze_at_tc = int(getattr(C, "DIGITAL_MAP_FREEZE_AT_TC", 0) or 0)
                map_frozen = bool(getattr(C, "DIGITAL_MAP_SEED_CONFIRMED", False))
                link.open()
                if bno is not None and self.fw_overrides.get("GYRO_ZUPT") == "true":
                    # Preludio inmóvil de 3 s. Conserva el reloj, la fase de las
                    # cámaras y la secuencia de ruido del banco durante la carrera.
                    stationary_bno = copy.deepcopy(bno)
                    dt = 0.01
                    stationary_bno.read(veh.heading_deg, 0.0)
                    deltas = []
                    for sample in range(1, 301):
                        rate = stationary_bno.read(veh.heading_deg, sample / 100)
                        # El adapter SIL integra con el mismo dt entero del firmware.
                        dt_ms = int(sample / 100 * 1000) - int((sample - 1) / 100 * 1000)
                        deltas.append(rate * dt_ms / 1000 if abs(rate) >= 1.0 else 0.0)
                    bias = fw.calibrate_stationary_yaw(deltas, dt)
                    print(f"[ZUPT] stationary_s=3.00 bias_dps={bias:.4f}", flush=True)
                if self.esp_loop_us is not None:
                    # The slow configuration represents the blocking 50 Hz driver.
                    fw.configure_servo_timing(blocking=self.esp_loop_us >= 20000)
                fw.push_serial2("READY")
                fw.setup()

                pi_k = 0
                t_k = _t_s()
                armed = False
                unarmed_left = _UNARMED_FRAMES
                max_us = int(self.max_time_s * 1e6) + fw.now_us
                loops = 0
                next_esp_us = fw.now_us
                loop_e_us = float(os.environ["TWIN_FW_LOOP_E_US"]) if os.environ.get("TWIN_FW_LOOP_E_US") else None
                loop_base_us = float(self.fw_params.get("loop_overhead_us", 300.0))
                loop_prev_est = None
                # Timing breakdown
                render_s = 0.0
                pi_s = 0.0
                other_s = 0.0

                while fw.now_us < max_us and stop_reason == "max_time":
                    if collision_cause:
                        break
                    t_loop_start = time.perf_counter()
                    if self.esp_loop_us is None or fw.now_us >= next_esp_us:
                        if self.battery is not None:
                            fw.set_param("battery_voltage_v", self.battery.terminal_voltage_v)
                        if self.esp_loop_us is not None:
                            next_esp_us = fw.now_us + self.esp_loop_us
                        fw.loop()
                        loops += 1
                    else:
                        # Run Pi frames during the idle time, without exposing
                        # future firmware outputs or skipping the next ESP tick.
                        next_pi_us = math.ceil((t_k + self.pi_period_s) * 1e6)
                        wake_us = min(next_esp_us, next_pi_us, max_us)
                        fw.advance(max(1, wake_us - fw.now_us))
                    link.drain_tx()
                    sim_t = _t_s()
                    t_loop_end = time.perf_counter()

                    if sim_t - progress_anchor_t >= _STUCK_WINDOW_S and armed:
                        dx = veh.x - progress_anchor_xy[0]
                        dy = veh.y - progress_anchor_xy[1]
                        # una vuelta de ~8 s vuelve al mismo punto: exigir que no haya girado
                        if math.hypot(dx, dy) < _STUCK_PROGRESS_MM and abs(veh.heading_deg - progress_anchor_hd) < 90.0:
                            stop_reason = "stuck"
                            break
                        progress_anchor_t = sim_t
                        progress_anchor_xy = (veh.x, veh.y)
                        progress_anchor_hd = veh.heading_deg

                    dbg_chunk = fw.pop_debug()
                    if dbg_chunk:
                        fw_debug = (fw_debug + dbg_chunk)[-8000:]
                        if "TERMINADO" in dbg_chunk:
                            terminado_seen = True
                        # TWIN_STOP_M2=1: barrido "llega a la 2a madera": corta ahí (lo de después es del parking)
                        if _STOP_M2 and ("2a madera" in fw_debug[-600:] or "G MADERA 2 od=" in fw_debug[-600:]):
                            stop_reason = "m2"
                            break

                    est = _parse_est(link._last_ack)
                    if _STOP_EXIT:
                        exit_seen = exit_seen or est == "I"
                        if exit_seen and est != "I" and est:
                            stop_reason = "exit"
                            break
                    if loop_e_us is not None and est != loop_prev_est:
                        # shortcut: supuesto sin medir (Pi apagada 11-26); medir lpm en est=E del journal
                        fw.set_param("loop_overhead_us", loop_e_us if est == "E" else loop_base_us)
                        loop_prev_est = est
                    if tof.params.roi_fov and not tof.park_roi:
                        pkf_s = _parse_ack_field(link._last_ack, "pkf")
                        tof.park_roi = bool(pkf_s) and int(float(pkf_s)) >= 0
                    tc = None
                    tc_s = _parse_ack_field(link._last_ack, "tc")
                    if tc_s is not None:
                        try:
                            tc = int(tc_s)
                        except ValueError:
                            pass
                    if surprise_judge is not None and armed:
                        event = surprise_judge.update(veh.x, veh.y, tc or 0, sim_t)
                        if event is not None and not event["correct"]:
                            stop_reason = "wrong_sign_side"
                            _log_trace({"est": est, "ack": link._last_ack})
                            break
                    tpr_s = _parse_ack_field(link._last_ack, "tpr")
                    tpr = int(tpr_s) if tpr_s else 12
                    if _STOP_TC and tc is not None and tc >= _STOP_TC:   # TWIN_STOP_TC=8: solo 2 vueltas
                        stop_reason = "tc"
                        break

                    if (
                        freeze_at_tc > 0
                        and not map_frozen
                        and tc is not None
                        and tc >= freeze_at_tc
                        and runtime is not None
                        # Esperar recta (no esquina): si se engancha la ruta
                        # a mitad del giro, el índice inicial queda mal.
                        and est in ("S", "C", "R")
                    ):
                        for s in field.signs:
                            runtime.digital.confirmed[(s.section, s.seat)] = s.driving_color
                        if "DIGITAL_MAP_SEED_CONFIRMED" not in saved_cfg and hasattr(
                            C, "DIGITAL_MAP_SEED_CONFIRMED"
                        ):
                            saved_cfg["DIGITAL_MAP_SEED_CONFIRMED"] = getattr(
                                C, "DIGITAL_MAP_SEED_CONFIRMED"
                            )
                        C.DIGITAL_MAP_SEED_CONFIRMED = True
                        # Planificador de vuelta solo si RACING_LINE pide qp/joint.
                        line = str(getattr(C, "RACING_LINE", "") or "").lower()
                        if line in ("qp", "joint") and not getattr(C, "ROUTE_PLANNER", False):
                            if "ROUTE_PLANNER" not in saved_cfg and hasattr(C, "ROUTE_PLANNER"):
                                saved_cfg["ROUTE_PLANNER"] = C.ROUTE_PLANNER
                            C.ROUTE_PLANNER = True
                        runtime.digital._route_key = None
                        runtime.digital._frozen_build_key = None
                        map_frozen = True
                        print(
                            f"[twin] mapa congelado tc={tc} est={est}: "
                            f"{len(runtime.digital.confirmed)} asientos "
                            f"ROUTE={getattr(C, 'ROUTE_PLANNER', False)} "
                            f"line={line or 'build_line'}",
                            flush=True,
                        )

                    spd = abs(veh.v)
                    if spd < _STOPPED_SPEED_MM_S and fw.motor_pwm() < 30:
                        if stopped_since is None:
                            stopped_since = sim_t
                    else:
                        stopped_since = None

                    if armed and terminado_seen and stopped_since and sim_t - stopped_since >= _STOPPED_HOLD_S:
                        stop_reason = "race_finished"
                        break
                    if armed and est == "T" and stopped_since and sim_t - stopped_since >= _STOPPED_HOLD_S:
                        stop_reason = "terminado"
                        break
                    # Estacionando (est=E) el carro se detiene en los settles: no es el final; el final llega con TERMINADO.
                    if armed and tc is not None and tc >= tpr and est != "E" and stopped_since and sim_t - stopped_since >= _STOPPED_HOLD_S:
                        stop_reason = "race_finished"
                        break

                    while sim_t >= t_k + self.pi_period_s:
                        t_end = t_k + self.pi_period_s
                        link.set_now_us(int(t_end * 1e6))
                        t_cam = max(0.0, t_k - self.cam_latency_s)
                        refresh_history()
                        px, py, ph = _pose_at(history, t_cam)
                        if cam_jitter > 0.0:
                            # Gauss-Markov: varía lento como el cabeceo real; ruido blanco por cuadro
                            # (45 mm de salto) no dejaba que el seguidor de la naranja la diera por estable.
                            _a = math.exp(-self.pi_period_s / cam_jit_tau) if cam_jit_tau > 0.0 else 0.0
                            cam_jit = _a * cam_jit + math.sqrt(1.0 - _a * _a) * cam_rng.normal(0.0, cam_jitter, 2)
                            px, py = px + float(cam_jit[0]), py + float(cam_jit[1])
                        t_render0 = time.perf_counter()
                        rfield = field
                        if cam_sjit > 0.0 and field.signs:
                            # solo lo que ve la cámara; choques y mapa siguen con la lata en su lugar
                            import dataclasses as _dc
                            rfield = _dc.replace(field, signs=[_dc.replace(
                                sg, x=sg.x + float(cam_rng.normal(0.0, cam_sjit)), y=sg.y + float(cam_rng.normal(0.0, cam_sjit)))
                                for sg in field.signs])
                        ofr = None
                        if oracle is not None and orc_mode == "1":
                            ofr = oracle.frame(rfield, px, py, ph, runtime.vision.min_contour_area)
                            frame = None
                        else:
                            frame = cam.render_camera(rfield, px, py, ph)
                        if oracle is not None and orc_mode == "collect":
                            # modo medición: render normal + oráculo; guarda (caja oráculo, caja de detect_on) por cuadro
                            _o = oracle.frame(rfield, px, py, ph, runtime.vision.min_contour_area)
                            _d = runtime.vision.detect_on(frame.copy())[1]
                            orc_log.write(json.dumps({"t": round(t_end, 3), "armed": armed, "pose": [px, py, ph],
                                                      "o": _o.truth, "d": {k: _d.get(k, []) for k in ("Red", "Green")}}) + "\n")
                        if frame is not None and cam_exp > 0.0:
                            acc = frame.astype(np.float32)
                            _n = int(os.environ.get("TWIN_CAM_EXPOSURE_N") or 3)
                            for _i in range(1, _n):
                                qx, qy, qh = _pose_at(history, max(0.0, t_cam - cam_exp * _i / (_n - 1)))
                                acc += cam.render_camera(rfield, qx, qy, qh)
                            frame = (acc / _n).astype(np.uint8)
                        if frame is not None and cam_warp is not None:
                            import cv2
                            if cam_warp_maps is None:
                                hh, ww = frame.shape[:2]
                                yy, xx = np.mgrid[0:hh, 0:ww].astype(np.float32)
                                cx, cy, rn = (ww - 1) / 2.0, (hh - 1) / 2.0, ww / 2.0
                                r2 = ((xx - cx) ** 2 + (yy - cy) ** 2) / rn ** 2
                                ux, uy = (xx - cx) / (1 + cam_warp[0] * r2), (yy - cy) / (1 + cam_warp[0] * r2)
                                ro = np.radians(cam_warp[3]) if len(cam_warp) > 3 else 0.0
                                cam_warp_maps = ((cx + np.cos(ro) * ux - np.sin(ro) * uy).astype(np.float32), (cy + np.sin(ro) * ux + np.cos(ro) * uy).astype(np.float32))
                            dy = cam_warp[1] + (float(cam_rng.normal(0.0, cam_warp[2])) if len(cam_warp) > 2 and cam_warp[2] > 0 else 0.0)
                            # obs(p) = modelo(c + (p - c)/(1 + k1 r^2) + dy): con k1 > 0 lo de la orilla sale más afuera, dy > 0 sube la imagen
                            frame = cv2.remap(frame, cam_warp_maps[0], cam_warp_maps[1] + np.float32(dy), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
                        if frame is not None and cam_noise > 0.0:
                            frame = np.clip(frame + cam_rng.normal(0.0, cam_noise, frame.shape), 0, 255).astype(np.uint8)
                        render_s += time.perf_counter() - t_render0
                        t_proc0 = time.perf_counter()
                        # El visor pinta imágenes cada N frames: el callback
                        # puede decir si este las usa (wants_images).
                        want_img = frame_callback is not None and getattr(
                            frame_callback, "wants_images", lambda: True)()
                        if sim_clk is not None:
                            sim_clk[0] = t_end
                        if _LOG_T:
                            print(f"[TWT] {t_end:.3f}")
                        result = runtime.process_frame(
                            frame, now=t_end, armed=armed,
                            need_bev_frame=want_img, oracle=ofr,
                        )
                        pi_ms = (time.perf_counter() - t_proc0) * 1000.0
                        pi_s += pi_ms / 1000.0
                        ack = link.try_readline()
                        if ack:
                            result.serial_ack = ack

                        if not armed:
                            unarmed_left -= 1
                            if unarmed_left <= 0:
                                runtime.arm(sleep_fn=lambda _s: None)
                                # arm() crea un DigitalMap limpio: la siembra
                                # del mapa conocido se repite aquí (si no, se
                                # perdía y SEED_CONFIRMED no tenía efecto).
                                if getattr(C, "DIGITAL_MAP_SEED_CONFIRMED", False):
                                    for s in field.signs:
                                        runtime.digital.confirmed[(s.section, s.seat)] = s.driving_color
                                if self.ruta_seed:
                                    _seed_pi(runtime, field, self.ruta_seed)
                                armed = True
                                armed_t = t_end
                                progress_anchor_t = t_end
                                progress_anchor_xy = (veh.x, veh.y)
                                progress_anchor_hd = veh.heading_deg
                        elif frame_callback:
                            view = SimFrameView(
                                t=t_end,
                                field=field,
                                vehicle=veh,
                                frame_result=result,
                                fw_debug_tail=fw_debug[-500:],
                                est=_parse_est(ack or link._last_ack),
                                tc=tc,
                            )
                            if not frame_callback(view):
                                stop_reason = "user_stop"
                                break

                        if seed_rec is not None and armed:
                            _record_seed(seed_rec, runtime, field, veh, tc, est, self.log_dir, self.seed, t_end, link, history)
                        _log_trace(
                            {
                                "pi_frame": True,
                                "pi_frame_ms": pi_ms,
                                "est": _parse_est(ack or link._last_ack),
                                "ack": ack or link._last_ack,
                            }
                        )
                        t_k = t_end
                        pi_k += 1
                        sim_t = _t_s()
                        if stop_reason != "max_time":
                            break

                    _log_trace({"est": est, "ack": link._last_ack})

                if runtime._last_heading is None and armed:
                    pass

        except FirmwareSetupError:
            stop_reason = "fw_setup_failed"
            raise
        finally:
            for k, v in saved_cfg.items():
                setattr(C, k, v)
            if log_file:
                log_file.close()
            refresh_history()
            fw.close()

        metrics = compute_metrics(
            trace,
            field,
            self.params.vehicle,
            armed_t=armed_t,
            stop_reason=stop_reason,
            collision_cause=collision_cause,
            collision_t=collision_t,
        )
        if surprise_judge is not None:
            metrics.update(surprise_judge.report())
        metrics["sign_contacts"] = sign_contacts
        metrics["signs_touched"] = len(sign_contacts)
        metrics["ignored_contacts"] = list(ignored_contacts.values())
        metrics["sim_loops"] = loops
        if self.battery is not None:
            metrics["pack_open_voltage_v"] = self.battery.open_voltage_v
            metrics["pack_resistance_ohm"] = self.battery.pack_resistance_ohm
            metrics["min_pack_voltage_v"] = self.battery.min_terminal_voltage_v
            metrics["peak_pack_current_a"] = self.battery.peak_pack_current_a
        wall = time.perf_counter() - t_wall0
        # Timing breakdown: accumulate over the whole simulation
        metrics["render_s"] = round(render_s, 3)
        metrics["pi_s"] = round(pi_s, 3)
        metrics["other_s"] = round(max(0.0, wall - render_s - pi_s), 3)
        metrics["wall_time_s"] = round(wall, 3)
        if armed_t is not None and metrics["total_time_s"] > 0:
            metrics["wall_per_sim_s"] = round(wall / metrics["total_time_s"], 3)
        return RunResult(
            metrics=metrics,
            trace=trace,
            field=field,
            camera_report=self.camera_report,
            wall_time_s=wall,
            stop_reason=stop_reason,
        )
