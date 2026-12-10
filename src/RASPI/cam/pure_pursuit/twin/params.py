"""Parámetros del twin Fox — defaults y procedencia (medido vs supuesto)."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from typing import Literal

import numpy as np

# Fuente única de dimensiones del carro: config.py (la Pi no puede importar twin/).
from .. import config as C
from ..motor_curve import forward_curve

Provenance = tuple[Literal["medido", "supuesto"], str]

_M = C.SENSOR_MOUNTS

# Campo -> (procedencia, nota breve en español)
PROVENANCE: dict[str, Provenance] = {}


def _prov(key: str, kind: Literal["medido", "supuesto"], note: str) -> None:
    PROVENANCE[key] = (kind, note)


@dataclass
class VehicleParams:
    # Largo solo del cuerpo del gemelo (huella/choques); la Pi sigue planeando con config.ROBOT_LENGTH_MM.
    # TWIN_PARK_REAL=1: 180 mm (medido por el equipo 12-02); TWIN_BODY_LENGTH_MM lo sobreescribe.
    length_mm: float = float(os.environ.get("TWIN_BODY_LENGTH_MM") or (180.0 if os.environ.get("TWIN_PARK_REAL") == "1" else C.ROBOT_LENGTH_MM))
    width_mm: float = C.ROBOT_WIDTH_MM
    wheelbase_mm: float = C.WHEELBASE_MM
    rear_overhang_mm: float = C.REAR_OVERHANG_MM
    front_overhang_mm: float = C.FRONT_OVERHANG_MM
    track_mm: float = C.TRACK_MM
    wheel_diameter_mm: float = C.WHEEL_DIAMETER_MM

    def __post_init__(self) -> None:
        _prov("vehicle.length_mm", "medido", "176 mm, medido en el carro 2026-10-22 — config.py")
        _prov("vehicle.width_mm", "medido", "125 mm, medido en el carro 2026-10-22 — config.py")
        _prov("vehicle.wheelbase_mm", "medido", "batalla 113 mm, confirmada por usuario — config.py")
        _prov("vehicle.rear_overhang_mm", "supuesto", "derivado (180-113)/2, pendiente medir")
        _prov("vehicle.front_overhang_mm", "medido", "176 − 113 − 21.8 = 41.2 mm (2026-10-22) — config.py")
        _prov("vehicle.track_mm", "supuesto", "solo dibujo; no entra al modelo bicicleta")
        _prov("vehicle.wheel_diameter_mm", "medido", "README llanta 43 mm")


@dataclass
class SteeringParams:
    # Grados de rueda (equivalente bicicleta) por 90° de comando de servo. v2: la
    # cremallera da ~44.5° equivalente a ±71° de comando (README §2.4), igual a los
    # dos lados (mismo piñón). Topes del .ino = SERVO_MIN_DEG/SERVO_MAX_DEG = 19..161 (±71°).
    # Medido 2026-10-22 en el tapete (calib/medidas_20261022/rango_tapete_p150, PWM 150, 3 rep. a ±1 mm),
    # radio al centro del eje trasero -> bici atan(113/R), centro 78:
    #   der: servo 1/4/8/16 -> R 123/130/142/166 mm, lineal 0.552 °/°servo (residuo < 0.2°).
    #   izq: servo 140/144 -> R 153/140 mm, lineal 0.588 °/°servo; de 148 a 156 se queda en R 134-136
    #   (la llanta de afuera ya no acompaña) -> tope ~39.9° (wheel_max_left_deg).
    # Las llantas abren ~53° a tope (llanta INTERIOR, a ojo); el equivalente bici que da el radio real
    # es 42.6° der / 39.9° izq. Con 53° bici el twin giraba en R ~85 mm.
    # Pendiente lineal (°rueda por 90° de servo) para las herramientas que la usan; el
    # modelo usa las tablas de abajo cuando existen.
    gain_left: float = 46.2
    gain_right: float = 57.0
    wheel_max_left_deg: float = 53.0    # bici a tope izq (R 134-136 mm de 148 a 156)
    wheel_max_right_deg: float = 53.0   # bici a tope der (R 123 mm en servo 1)
    # 2026-10-24 (logs_tof/servo_desde55/95_*, PWM 150, 1.35 m recto, BNO): llegando al 75 desde
    # 55 la rueda queda 1.1-1.45° a la der, desde 95 0.9-1.1° a la izq -> centro 75 (±0.3) y juego.
    # El 78 de antes era la mitad de 1..156, no el recto medido (SeguirRuta va derecho con 75).
    # 74.5: el ajuste a las 4 vueltas de referencia (3 antihorario + 1 horario) queda medio
    # punto a la derecha del 75 de las rectas (dentro de su ±0.3 + el juego).
    servo_center_deg: float = 74.5
    servo_min_deg: float = 1.0
    servo_max_deg: float = 156.0
    slew_deg_per_s: float = 600.0
    deadband_deg: float = 0.5   # zona muerta electrónica del servo; el juego mecánico va en backlash_deg
    # Juego mecánico servo->ruedas (unidades de servo a cada lado): las llantas se quedan
    # atrás del cuerno del servo hasta que el juego se cierra (histéresis).
    backlash_deg: float = float(os.environ.get("TWIN_BACKLASH_DEG") or 1.5)
    # TWIN_REV_BACKLASH_DEG: juego (unidades de servo) en reversa/coast; la 70/2 real sigue girando 0.05 °/mm (antihorario,
    # servo nuevo) / 0.025 (horario) tras el tope con el volante al centro, el twin 0.016/0.028 (1.5 de juego).
    backlash_rev_deg: float = float(os.environ.get("TWIN_REV_BACKLASH_DEG") or 1.5)
    # Retraso de primer orden de las ruedas detrás del servo (s); 0 = sin retraso.
    # 2026-10-24: ajustado repitiendo los comandos de las 3 vueltas de referencia (rms del giro
    # por ventana de 0.5 s: 8° sin retraso -> 1.4° con 0.10 s; 0.06 o 0.14 dan ~3.4°).
    lag_tau_s: float = 0.10
    # Radio medido -> rueda bici atan(113/R), contra unidades de servo desde el centro YA sin el
    # juego (llegando desde el centro, la rueda va backlash_deg atrás del comando).
    #   2026-10-24 arcos PWM 150 (logs_tof/arco_s*): der 60/45 -> 8.7/18.2°, izq 90/105 -> 7.3/15.0°,
    #   tope der 1 -> 42.5° (R 120-123). 2026-10-22 tapete (medidas_20261022/rango_tapete_p150):
    #   der 16/8/4 -> R 166/142/130 mm, izq 140/144 -> R 153/140, 148..156 -> R 134-136.
    # La izquierda gira ~15 % menos que la derecha con el mismo comando (hasta ~30 unidades).
    # Izquierda hasta 28.5: los arcos a PWM 150 (7.3/15.0°) ×1.04, lo que pide el ajuste a las
    # vueltas a 255 en los dos sentidos (la derecha queda como en los arcos).
    # 2026-10-27, usuario: el tope es 53° parejo en los dos lados (los 42.6/39.9 medidos se quedan cortos
    # al salir del cajón en el carro real). Se conservan los arcos medidos hasta 28.5 unidades (curvas de
    # las vueltas, validadas con las vueltas de referencia) y de ahí recta hasta 53° en el tope.
    table_right: tuple[tuple[float, float], ...] = (
        (0.0, 0.0), (13.5, 8.7), (28.5, 18.2), (72.5, 53.0))
    table_left: tuple[tuple[float, float], ...] = (
        (0.0, 0.0), (13.5, 7.6), (28.5, 15.6), (71.5, 53.0))

    def __post_init__(self) -> None:
        k = float(os.environ.get("TWIN_LEFT_K") or 1.0)
        if k != 1.0 and self.table_left:
            # Curvatura real a la izquierda / la de la tabla (orillas360-406, yaw/od vs servo: 0.72-0.80 en servo 80-120).
            us = sorted({u for u, _ in self.table_left} | {40.0, 50.0, 60.0})
            self.table_left = tuple((u, math.degrees(math.atan(k * math.tan(math.radians(table_wheel_deg(u, self.table_left))))))
                                    for u in us)
        _prov("steering.gain_left/right", "supuesto", "pendiente lineal solo para herramientas; el modelo usa las tablas")
        _prov("steering.table_left/right", "medido", "arcos 2026-10-24 (PWM 150, BNO+encoder) + radios en tapete 2026-10-22, centro 75")
        _prov("steering.servo_center_deg", "medido", "2026-10-24: 75 ±0.3 en rectas; 74.5 del ajuste a 4 vueltas (antihorario y horario)")
        _prov("steering.lag_tau_s", "medido", "2026-10-24: ajuste a las vueltas de referencia (0.10 s)")
        _prov("steering.backlash_deg", "medido", "2026-10-24: ±1.5 unidades (rueda ±1.0-1.3° según de dónde llega)")
        _prov("steering.wheel_max_left/right_deg", "medido", "R min tapete 2026-10-22: izq 134-136 mm (148..156), der 123 mm (servo 1)")
        _prov("steering.slew_deg_per_s", "supuesto", "SG90 datasheet 0.1 s/60°")
        _prov("steering.deadband_deg", "supuesto", "zona muerta del servo; lo de 'correcciones de 1-2 no mueven las llantas' (2026-10-21) es el juego (backlash_deg)")
        tau = os.environ.get("TWIN_SERVO_TAU")
        if tau:
            self.lag_tau_s = float(tau)
            _prov("steering.lag_tau_s", "supuesto", f"TWIN_SERVO_TAU={tau} (barrido de respuesta del servo)")
        slew = os.environ.get("TWIN_SERVO_SLEW")
        if slew:
            self.slew_deg_per_s = float(slew)
            _prov("steering.slew_deg_per_s", "medido", f"TWIN_SERVO_SLEW={slew} (arranque real del cajón, servo parado sobre el tapete)")
        tope = os.environ.get("TWIN_GIRO_TOPE")
        if tope:
            # Tope experimental "der,izq" en grados de bicicleta.
            der, izq = (float(x) for x in tope.split(","))
            self.table_right = self.table_right[:-1] + ((self.table_right[-1][0], der),)
            self.table_left = self.table_left[:-1] + ((self.table_left[-1][0], izq),)
            self.wheel_max_right_deg, self.wheel_max_left_deg = der, izq
            _prov("steering.wheel_max_left/right_deg", "supuesto", f"TWIN_GIRO_TOPE={tope} (tope experimental)")


@dataclass
class MotorParams:
    # 2026-10-24 a 12.1-11.9 V (logs_tof/freno*/suelto*): 150 -> 394-404, 255 -> 789-826 mm/s
    # (una de 679 con el motor caliente). Es la batería con la que se corre; a 12.5 V
    # (2026-10-21) era k 4.02, pwm0 42.1 (80→152, 120→315, 255→856 mm/s).
    # 2026-11-17 motor N30 30:1 (N30Test, twin/calib/medidas_20261117). A 11.88 V (la de
    # carrera): 100 -> 503, 150 -> 798, 180 -> 1062, 255 -> 1501 mm/s -> k 6.51, pwm0 22.9.
    # Con la pila a tope: k 6.64, pwm0 16.6 (255 -> ~1575). N20: k 3.82, pwm0 45.5.
    k_mm_s_per_pwm: float = 6.51
    pwm0: float = 22.9
    # Reversa 2026-10-24 (logs_tof/rev_*, 11.93 V): 150 -> 321 mm/s, 255 -> 697-706 mm/s
    # (adelante 400/800). Arranca más tarde: pwm0 propio.
    # N30 2026-11-17 en piso: 100 -> 370, 140 -> 624, 180 -> ~850 mm/s (60 -> ~70-117, fuera
    # de la recta) -> k 6.0, pwm0 37.6. Arrancando de golpe la llanta patina. N20: 3.61 / 61.0.
    k_rev_mm_s_per_pwm: float = 6.0
    pwm0_rev: float | None = 37.6
    # N30: 63 % de v a 270-320 ms y 90 % a 580-660 ms adelante (velocidad de 50 ms) -> ~0.28 s. N20: 0.173.
    tau_drive_s: float = 0.28
    tau_coast_s: float = 0.091
    # Rodando suelto (A1=A2=LOW) la caja frena casi parejo, no exponencial: 2026-10-24 desde
    # 798/826 mm/s rueda 113/123 mm y desde 404 rueda 31 mm (cinta) -> 2.6-2.8 m/s². None = tau_coast_s.
    # N30 (30:1) rueda mucho más: desde 803 -> 329 mm en 885 ms, desde 1409 -> 944 mm en 1.5 s
    # (encoder, sin patinar) -> ~1.0 m/s². N20: 2700.
    coast_decel_mm_s2: float | None = 1000.0
    # Freno en corto (A1/A2 en una dirección, PWM 0 = setMotor(0) del .ino). 2026-10-24:
    # desde 400 mm/s para en 6-7 mm (cinta = encoder) -> ~12 m/s²; desde 790 las llantas se
    # bloquean: el encoder ve 13-23 mm y el carro se resbala 24-51 mm más (ToF/cinta) -> ~5.5 m/s².
    # N30 2026-11-17: desde 500 para en 26 mm (~4.8 m/s², sin patinar); reversa desde 351/630/864
    # en 13/31/56 mm (encoder). Desde 1066 y 1502 se bloquea: encoder 64/88 mm (~0.06·v) y desde
    # 1502 el carro se resbala ~15 cm más (cinta) -> ~240 mm en total, ~4.7 m/s².
    # N20: 12000 / 550 / 5500 / 0.02.
    brake_decel_mm_s2: float = 5000.0
    # arriba de esto la llanta se bloquea y el carro patina
    brake_lock_speed_mm_s: float = 600.0
    brake_slide_decel_mm_s2: float = 4700.0
    # la llanta bloqueada se para en ~v·tau (lo que cuenta el encoder)
    brake_wheel_tau_s: float = 0.06
    # p8_curva: PWM 160 a servo 15 (casi tope) −11%, a servo 40 −2%.
    scrub_coeff: float = 0.12
    # Perfil opcional de avance, con una corrección suave en PWM alto.
    forward_curve: tuple[tuple[float, float], ...] = ()
    high_pwm_knee: float = 205.0
    high_pwm_gain_mm_s_per_pwm2: float = 0.0
    forward_accel_tau_s: float | None = None
    forward_accel_limit_mm_s2: float | None = None
    # El umbral de despegue crece con el cuadrado del ángulo normalizado.
    breakaway_pwm: float = 0.0
    breakaway_turn_pwm: float = 0.0
    # Tope de aceleración por agarre; None = sin tope. 0.8·0.55·g (no medido; las llantas patinan ~1 cm al arrancar).
    a_max_mm_s2: float | None = 4316.0
    # Reversa de golpe: las llantas patinan al arrancar (el carro jala con el peso adelante).
    # 2026-10-24: 255 sin rampa -> encoder 661 mm, cinta 550 (11 cm que patinó); 150 -> 1.3 cm;
    # con la rampa de 300 ms del .ino (MOTOR_REV_RAMPA_MS) -> nada. Arriba de este tope de
    # aceleración el carro acelera al tope y la llanta sube sola con rev_spin_tau_s.
    a_max_rev_mm_s2: float | None = 1200.0
    rev_spin_tau_s: float = 0.06
    # En reversa a tope el círculo sale más abierto (las delanteras derrapan de lado):
    # 2026-10-24, N20, PWM -150: servo 1 -> R 138 mm; servo 156 -> R 162 mm.
    # La escala aproxima la apertura por deslizamiento. Los radios de reversa del N30 siguen pendientes.
    reverse_wheel_scale: float = 0.90
    reverse_radii_mm: tuple[float, float] | None = None  # derecha, izquierda
    slow_forward_radii_mm: tuple[float, float] | None = None  # derecha, izquierda; adelante a tope despacio (parking)
    slow_forward_v_mm_s: float = 250.0
    # Tope lateral medido (p8_curva_rapida): arriba de esto la curva se abre (subviraje); None = sin tope.
    # Der (servo 5/20) ~2610-2860, izq (servo 134) ~2400.
    a_lat_right_mm_s2: float | None = 2750.0
    a_lat_left_mm_s2: float | None = 2400.0

    def __post_init__(self) -> None:
        _prov("motor.k/pwm0", "medido", "2026-10-24 escalones 150/255 a 12.1-11.9 V (a 12.5 V: k 4.02, pwm0 42.1)")
        _prov("motor.coast_decel_mm_s2", "medido", "2026-10-24 suelto desde 255/150: 2.6-2.8 m/s² parejo")
        _prov("motor.reversa", "medido", "2026-10-24: k_rev/pwm0_rev (150/255), patinado al arrancar (cinta), radios a tope en reversa")
        _prov("motor.brake_*", "medido", "2026-10-24 freno desde 150 (6-7 mm) y 255 (encoder 13-23 + patina 24-51 mm)")
        _prov("motor.tau_drive_s", "medido", "calib 2026-10-21 escalones 90/160/230")
        _prov("motor.tau_coast_s", "medido", "calib 2026-10-21 coast 120/230")
        _prov("motor.scrub_coeff", "medido", "calib 2026-10-21 p8_curva: −11% a servo 15, −2% a 40 (PWM 160)")
        _prov("motor.a_lat_left/right_mm_s2", "medido", "calib 2026-10-21 p8_curva_rapida: 2360-2860 mm/s² según servo")
        _prov("motor.a_max_mm_s2", "supuesto", "mu*fracción en eje trasero*g")
        rws = os.environ.get("TWIN_REV_WHEEL_SCALE")
        if rws:
            # 11-25 real 254/255 (N30): reversa a tope R ~16-17 cm; 0.65 da 113/tan(0.65*53°) ≈ 165 mm.
            self.reverse_wheel_scale = float(rws)
            _prov("motor.reverse_wheel_scale", "medido", f"TWIN_REV_WHEEL_SCALE={rws} (real R reversa 16-17 cm)")
        reverse_radii = os.environ.get("TWIN_REV_RADII_MM")
        if reverse_radii:
            right_mm, left_mm = (float(value) for value in reverse_radii.split(","))
            if not all(math.isfinite(radius) and radius > 0 for radius in (right_mm, left_mm)):
                raise ValueError("TWIN_REV_RADII_MM requiere radios positivos y finitos: der,izq")
            self.reverse_radii_mm = right_mm, left_mm
            _prov("motor.reverse_radii_mm", "medido", f"TWIN_REV_RADII_MM={reverse_radii} (radios al eje trasero)")
        slow_fwd = os.environ.get("TWIN_FWD_SLOW_RADII_MM")
        if slow_fwd:
            # 11-28, 98 corridas reales (tele, fase 40 a tope estable): adelante servo 1 R 145, servo 156 R 172 a 90 mm/s mediana.
            right_mm, left_mm = (float(value) for value in slow_fwd.split(","))
            if not all(math.isfinite(radius) and radius > 0 for radius in (right_mm, left_mm)):
                raise ValueError("TWIN_FWD_SLOW_RADII_MM requiere radios positivos y finitos: der,izq")
            self.slow_forward_radii_mm = right_mm, left_mm
            _prov("motor.slow_forward_radii_mm", "medido", f"TWIN_FWD_SLOW_RADII_MM={slow_fwd} (adelante < {self.slow_forward_v_mm_s:.0f} mm/s)")
        if os.environ.get("TWIN_REPLAY_CAL") == "1":
            # Replay de estacionamiento (fase 70, orillas492/493/495): sin esto el tramo 1 a tope en reversa
            # gira 0.52 °/mm en el gemelo contra 0.357 real (radio por defecto ~113 mm). 160 mm dio el mejor banco CCW.
            if reverse_radii is None:
                self.reverse_radii_mm = (160.0, 160.0)
                _prov("motor.reverse_radii_mm", "medido", "TWIN_REPLAY_CAL=1 (orillas492/493/495 tramo 1 de fase 70)")
            if slow_fwd is None:
                self.slow_forward_radii_mm = (145.0, 172.0)
                _prov("motor.slow_forward_radii_mm", "medido", "TWIN_REPLAY_CAL=1 (11-28, adelante lento)")
        if os.environ.get("TWIN_MOTOR_REAL") == "1":
            # Curva efectiva bajo carga: pendiente media de los ACK y recuperación
            # progresiva del extremo medido con el N30 en recta a fondo.
            self.k_mm_s_per_pwm = 5.0 * 12.0 / 12.5
            self.pwm0 = 17.0 * 12.5 / 12.0
            # A 12.5 V: 5*(255-17) + 0.154*(255-205)**2 = 1575 mm/s.
            self.high_pwm_gain_mm_s_per_pwm2 = 0.154 * 12.0 / 12.5
            # Respuesta efectiva en pista. Solo cambia la aceleración de avance.
            self.forward_accel_tau_s = 0.40
            self.forward_accel_limit_mm_s2 = 2600.0
            self.breakaway_pwm = 85.0 * 12.5 / 12.0
            self.breakaway_turn_pwm = 45.0 * 12.5 / 12.0
            _prov("motor.carrera", "supuesto", "N30 en tapete + transitorios ACK/od 2026-11-23")
        # TWIN_VBAT: voltaje de la pila. k/pwm0 se midieron a ~12.0 V; el PWM rinde ∝ V y el PWM de
        # arranque (fricción fija) sube ∝ 1/V. Comprobado con orillas36 (2026-11-11, pila baja):
        # real 130 -> 264, 255 -> 722 mm/s; con TWIN_VBAT=11.1 el modelo da 281 / 719.
        vb = os.environ.get("TWIN_VBAT")
        if vb:
            f = float(vb) / 12.0
            self.k_mm_s_per_pwm *= f
            self.high_pwm_gain_mm_s_per_pwm2 *= f
            self.k_rev_mm_s_per_pwm *= f
            self.pwm0 /= f
            self.breakaway_pwm /= f
            self.breakaway_turn_pwm /= f
            if self.pwm0_rev is not None:
                self.pwm0_rev /= f
            _prov("motor.v_batt", "medido", f"TWIN_VBAT={vb} V: k x{f:.3f}, pwm0 /{f:.3f}")

        if os.environ.get("TWIN_MOTOR_CURVA_REAL") == "1":
            self.forward_curve = forward_curve(float(vb) if vb else 12.0)
            _prov("motor.forward_curve", "medido", "N30 2026-11-17, PWM en piso a 11.88 V y carga plena")

        bk = os.environ.get("TWIN_BREAKAWAY")
        if bk:
            # 12-09 real 1111-1118 (56 arranques de parking): con pw 70-88 y volante a tope el carro se mueve en <0.1 s; el gemelo
            # (92 + 49 a tope = 141) esperaba 0.3-0.36 s a que el ESP subiera el pwm: fase 70 5.0 s vs 4.4, parking 14.7 vs 10.9-12.6 s.
            self.breakaway_pwm, self.breakaway_turn_pwm = (float(v) for v in bk.split(","))
            _prov("motor.breakaway", "medido", f"TWIN_BREAKAWAY={bk} (base,vuelta): arranque en parking real 1111-1118")


def physical_motor(mass_kg=0.70, gear=1.5, v_batt=12.6, mu=0.8, rear_frac=0.55,
                   eff=0.9, wheel_d_mm=43.0, j_rotor=2.5e-9) -> dict:
    """Motor desde la hoja de datos: N20 50:1 (460 rpm, 0.14 N·m bloqueo, 0.1/1.6 A a 12 V)
    + etapa LEGO `gear`. DC lineal: dv/dt = (v0*d - v)/tau, tau = m_ef*v0/F_bloqueo."""
    r = wheel_d_mm / 2000.0
    v0 = 460.0 * v_batt / 12.0 / gear / 60.0 * math.pi * wheel_d_mm   # mm/s sin carga
    f_s = 0.14 * v_batt / 12.0 * gear * eff / r                         # N en la rueda
    f_int = 0.1 / 1.6                                                   # fricción interna (corriente sin carga)
    f_roll = 0.015 * mass_kg * 9.81 / f_s
    m_ef = mass_kg + j_rotor * (50.0 * gear) ** 2 / r ** 2
    k = v0 / (255.0 * (1.0 - f_int))
    return dict(k_mm_s_per_pwm=k, k_rev_mm_s_per_pwm=k, pwm0=255.0 * (f_int + f_roll),
                tau_drive_s=m_ef * v0 / 1000.0 / f_s, a_max_mm_s2=mu * rear_frac * 9810.0)


@dataclass
class EncoderParams:
    counts_per_mm: float = 7.523  # N30 7 CPR, medido 2026-11-17; N20 era 5.45
    slip_bias_sigma: float = 0.01
    slip_c_acc: float = 2e-5
    slip_c_acc_cap: float = 0.05
    slip_c_scrub: float = 0.02
    slip_c_speed: float = 0.0  # multiplicador por velocidad absoluta de la rueda (mm/s)

    def __post_init__(self) -> None:
        _prov("encoder.counts_per_mm", "medido", "calib 2026-10-19 enc_runs (CalibFox x4): 5.45 cuentas/mm")
        _prov("encoder.slip_*", "supuesto", "deriva multiplicativa por acel/scrub")


@dataclass
class GyroParams:
    bias_sigma_dps: float = 0.1
    bias_walk_dps_per_sqrt_s: float = 0.02
    white_noise_dps: float = 0.15
    scale_error_sigma: float = 0.01

    def __post_init__(self) -> None:
        _prov("gyro.noise", "supuesto", "MPU6050 post-calibración; sin deadzone |gz|<1 del .ino")


@dataclass
class BnoParams:
    """IMU del hardware nuevo: BNO085, Game Rotation Vector (sin magnetómetro).

    El yaw ya viene fusionado en el chip: casi sin error de escala y con una
    deriva lenta (~0.5°/min, caminata). La salida se refresca a update_hz.
    """
    scale_error_sigma: float = 0.001
    scale_bias: float = 0.0   # sesgo fijo del chip (TWIN_PARAMS bno.scale_bias); real 11-26: yaw +3°/vuelta
    drift_walk_deg_per_sqrt_s: float = 0.065   # ~0.5° de desvío en 1 min
    noise_deg: float = 0.15                    # Gauss-Markov lento (no ruido blanco)
    noise_tau_s: float = 0.5
    update_hz: float = 200.0

    def __post_init__(self) -> None:
        _prov("imu.bno085", "supuesto", "datasheet BNO08x (Game Rotation Vector), medir en pista")


@dataclass
class UltrasonicMount:
    right_mm: float
    forward_mm: float
    direction_deg: float


@dataclass
class UltrasonicParams:
    max_range_mm: float = 2000.0
    cone_half_deg: float = 15.0
    ray_step_deg: float = 1.0
    max_incidence_deg: float = 20.0
    noise_sigma_mm: float = 3.0
    noise_rel: float = 0.005
    sound_mm_per_us: float = 0.343
    # Orden = id del sonar en el SIL (0=L 1=R 2=F). Fuente: config.SENSOR_MOUNTS.
    # A 15 mm del costado (chasis 130). Si el transductor queda a <1 cm de la
    # pared, leerDistancia trunca a 0 cm y lo convierte en 200.
    mounts: tuple[UltrasonicMount, ...] = tuple(
        UltrasonicMount(*_M[k]) for k in ("us_left", "us_right", "us_front")
    )

    def __post_init__(self) -> None:
        _prov("ultrasonic.mounts", "supuesto", "laterales a 15 mm del costado; frontal al morro")
        _prov("ultrasonic.cone", "supuesto", "HC-SR04 ~30° total; README guiñada >30°")


@dataclass
class ToFMount:
    right_mm: float
    forward_mm: float
    direction_deg: float


@dataclass
class ToFParams:
    # ROI 8x8 en los 4 (firmware 0e8f889): cono ~13-14° total (NOTAS_TOF.md). Con ROI 16 eran 13.5.
    half_fov_deg: float = 7.0
    # TWIN_TOF_ROI=1: semicampo según el ROI que fija el .ino (frontal 16, trasero 8, laterales 8 y 16 desde que
    # empieza el parking, tofLatConoPark). ROI n -> atan(n/16 * tan(roi16_half_deg)); AN5191: 27° con ROI 16.
    roi_fov: bool = os.environ.get("TWIN_TOF_ROI") == "1"
    roi16_half_deg: float = float(os.environ.get("TWIN_TOF_ROI16_HALF_DEG") or 13.5)
    park_roi_ids: tuple[int, ...] = (0, 1)
    ray_step_deg: float = 1.5
    # Pared negra visible a 80 cm en Short y a 150 cm en Long (calib 2026-10-21 tof); 250 era del VL53L0X.
    black_wall_max_mm: float = 1500.0
    # Lectura medida contra distancia real, pared negra, Short ROI 16 (lo que usa el firmware en L/R/atrás):
    # +19 mm cerca y desde ~60 cm el cono ve el piso (800 -> 610, se satura). Solo para los ids de abajo.
    short_map_true_mm: tuple[float, ...] = (100.0, 200.0, 300.0, 450.0, 600.0, 800.0)
    # ROI 8 (firmware desde 0e8f889 + status 2 hasta 900 desde 0e8d54b): lateral izq Short ROI 8 50 ms, calib 2026-10-21.
    short_map_read_mm: tuple[float, ...] = (96.0, 195.0, 297.0, 450.0, 592.0, 760.0)
    short_map_ids: tuple[int, ...] = (0, 1, 2)
    # Curva propia por id (reemplaza la de arriba). Derecho (1): corridas 35-42 del 2026-11-11, real
    # sacado de la pared de enfrente (pasillo 1000, ancho tL+tR+70 = 985-1016 con el carro centrado):
    # exacto hasta ~45 cm y luego se queda en 460-500 (55 cm -> 463, 65 -> 484, 75 -> ~500).
    # L y R medidos 2026-11-20 (carro paralelo a la pared de la pista, TofDiag ROI 8 Short, mediana de ~9):
    # los mismos puntos que TOF_CAL_* del firmware, que los corrige de vuelta (carro y gemelo leen igual).
    short_map_by_id: dict[int, tuple[tuple[float, ...], tuple[float, ...]]] = field(
        default_factory=lambda: {
            0: ((100.0, 200.0, 300.0, 400.0, 500.0, 600.0, 700.0, 800.0),
                (95.0, 193.0, 292.0, 380.0, 481.0, 559.0, 626.0, 669.0)),
            1: ((100.0, 200.0, 300.0, 400.0, 500.0, 600.0, 700.0, 800.0),
                (97.0, 193.0, 295.0, 395.0, 488.0, 571.0, 653.0, 695.0)),
        })
    # Frontal Long (calib 2026-10-19 frontal_estatica, pared negra): +32 a 30 cm y ~+20 cm de 60 a 150,
    # con ±7..20 cm de ruido, y casi todo con status 2/7. El firmware (leerToF) solo acepta status 0:
    # en las corridas del 2026-11-09 (14:27, 14:35) el frontal salió -1 el 57-68 % de las lecturas y
    # nunca leyó más de 1312 mm. Antes el gemelo daba el frontal exacto y válido el 94 % hasta 1.5 m.
    long_map_true_mm: tuple[float, ...] = (300.0, 600.0, 1000.0, 1500.0)
    long_map_read_mm: tuple[float, ...] = (332.0, 787.0, 1217.0, 1690.0)
    long_map_ids: tuple[int, ...] = (3,)
    # Ruido del frontal válido: carrera orillas35 (2026-11-11) salto >50 mm entre lecturas válidas 1.7 % (el gemelo
    # con 60 daba 24-27 %); parado a 228 mm sd 4 mm.
    long_noise_sigma_mm: float = 15.0
    # Probabilidad de status 0 por lectura y lectura máxima que llega como status 0, por id (0=L 1=R 2=atrás 3=frente).
    # Trasero (2) desconectado en el carro v2 (2026-11-11, el usuario): siempre -1.
    # orillas35 en carrera: tL -1 6 %, tR -1 2 %, tF -1 89 % (el gemelo daba 0-3 / 0 / 72-78 %).
    # Trasero revivido (2026-11-12): misma probabilidad que el izquierdo, sin medir en carrera.
    status_ok_prob_by_id: tuple[float, ...] = (0.94, 0.98, 0.94, 0.11)
    # Debajo de esta distancia real el sensor da status 0 siempre y el ruido de noise_sigma_mm (frontal parado
    # a 228 mm en orillas35: 0 % de -1, sd 4). 0 = sin zona cercana.
    near_ok_mm_by_id: tuple[float, ...] = (0.0, 0.0, 0.0, 300.0)
    max_read_mm_by_id: tuple[float, ...] = (4000.0, 4000.0, 4000.0, 1320.0)
    max_range_mm: float = 4000.0
    noise_sigma_mm: float = 5.0
    noise_rel: float = 0.01
    # Sesgo oblicuo medido (config LOC_TOF_MAX_INC_DEG: real - rayo central -1/-4/-20/-71 mm a 0-20/20-30/30-40/40-60°).
    # () = apagado; TWIN_PARAMS tof.oblique_deg / tof.oblique_bias_mm.
    oblique_deg: tuple[float, ...] = ()
    oblique_bias_mm: tuple[float, ...] = ()
    sample_period_s: float = 1.0 / 30.0
    # Orden = índice de tofMm[] (0=L 1=R 2=atrás 3=frente). Firmware v2: L/R/atrás
    # en Short (50 Hz, ~1.3 m); frente en Long (30 Hz, 4 m). Sin medir en el carro.
    sample_period_s_by_id: tuple[float, ...] = (0.020, 0.020, 0.020, 1.0 / 30.0)
    max_range_mm_by_id: tuple[float, ...] = (1300.0, 1300.0, 1300.0, 4000.0)
    reflectivity: dict[str, float] = field(
        default_factory=lambda: {"wall": 0.04, "magenta": 0.6, "sign": 0.5}
    )
    # Orden = índice de tofMm[] en el firmware (0=L 1=R 2=atrás 3=frente).
    # Fuente: config.SENSOR_MOUNTS. El frontal es del hardware nuevo.
    mounts: tuple[ToFMount, ...] = tuple(
        ToFMount(*_M[k]) for k in ("tof_left", "tof_right", "tof_rear", "tof_front")
    )

    def __post_init__(self) -> None:
        _prov("tof.reflectivity", "supuesto", "VL53 en pared negra vs magenta vs señal")
        _prov("tof.black_wall_max_mm", "medido", "calib 2026-10-21 tof: negro visible a 800 (Short) y 1500 mm (Long)")
        _prov("tof.short_map", "medido", "calib 2026-10-21 lateral izq Short ROI 16 50 ms, todo status 0; der/atrás sin medir (misma curva)")
        _prov("tof.long_map", "medido", "calib 2026-10-19 frontal Long ROI 8; status/tope por id: corridas 2026-11-09 (tF -1 57-68 %, máx 1312)")
        _prov("tof.mounts", "supuesto", "L/R/atrás/frente; frente nuevo, espejo del trasero; pendiente medir")
        _prov("tof.rate_range", "supuesto", "firmware v2: L/R/atrás Short 20 ms (50 Hz, ~1.3 m), frente Long 33 ms (30 Hz, 4 m); ST: modo Short máx 50 Hz y ~1.3 m; sin medir en el carro")


@dataclass
class CameraParams:
    width: int = 640
    height: int = 480
    # Pinhole equivalente del lente del carro nuevo, ajustado por PnP a bev_calib.npz
    # (2026-11-04, error 3.2 px). El "120°" del README es el lente con distorsión.
    hfov_deg: float = getattr(C, "CAMERA_HFOV_DEG", 74.0)
    # Montaje medido (config.py): ~25° bajo el horizonte.
    tilt_deg: float = C.CAMERA_TILT_DEG
    # Lente por encima del techo. 90 + 7 mm: la LiPo 3S (~24 mm acostada)
    # reemplaza a la Pi 4 (~17 mm) en el centro. No está medido con regla.
    height_mm: float = C.CAMERA_HEIGHT_MM
    # En el morro, a la altura del sonar frontal. El lente de la foto queda ahí.
    forward_from_rear_axle_mm: float = C.CAMERA_FWD_MM
    right_mm: float = C.CAMERA_RIGHT_MM
    # Rotación cámara -> robot (derecha, adelante, arriba) de una calibración
    # real. Si es None se arma solo con tilt_deg (sin roll ni yaw).
    rotation_cam_to_robot: tuple | None = None
    k1: float = 0.0
    k2: float = 0.0
    # 3x3 de la imagen YA enderezada (newK de lens_calib.npz). None = hfov.
    K: tuple | None = None
    # Equidistante (r = f·θ) pone el horizonte en el borde y el verde pasa
    # el corte de 1000 px hasta ~80 cm. En la carrera mueve el pie de la
    # lata y el primer rojo del oeste se come a los 10 s. Apagado: el BEV
    # largo ya muestra el carril y la config de 50° sigue terminando.
    equidistant: bool = False
    wall_height_mm: float = 100.0
    sign_height_mm: float = 100.0
    # Vibración de la cámara: cada cuadro se dibuja desde la pose movida N(0, jitter_mm) en x/y.
    # Medido 2026-11-11 reproduciendo orillas48 por el DigitalMap: dentro de una misma pasada los votos de
    # una lata se dispersan ~68 mm (radial) en el carro y ~20 en el gemelo -> sqrt(68²-20²)/sqrt(2) ≈ 45.
    # TWIN_CAM_JITTER_MM lo cambia. Apagado (0): moviendo la cámara entera, por cuadro el seguidor de la
    # naranja nunca la daba por estable (0/1338 cuadros) y lento (tau 0.3 s) chocaba N/T2 en la 1a recta;
    # la dispersión real es de las latas, no de toda la imagen.
    jitter_mm: float = 0.0
    # Correlación en el tiempo de la vibración (TWIN_CAM_JITTER_TAU_S). 0 = ruido blanco por cuadro.
    jitter_tau_s: float = 0.3

    def __post_init__(self) -> None:
        _prov("camera.hfov", "medido", "NoIR ancho ~120° (README); el PnP del .npz no se usa")
        _prov("camera.tilt_deg", "medido", "45° hacia el piso, confirmado por usuario")
        _prov("camera.jitter_mm", "medido", "dispersión de votos por pasada, orillas48 vs gemelo (2026-11-11)")
        _prov("camera.height_mm", "supuesto", "97 mm = 90 + 7 (LiPo vs Pi4), medir con regla")
        _prov(
            "camera.forward_from_rear_axle_mm",
            "supuesto",
            "140 mm, en el morro, a la altura del sonar frontal",
        )
        if self.K is None and os.environ.get("TWIN_LENS_CALIB"):
            lens = np.load(os.environ["TWIN_LENS_CALIB"])
            self.K = tuple(map(tuple, lens["newK"].tolist()))
            self.width, self.height = (int(v) for v in lens["size"])
            _prov("camera.K", "medido", "lens_calib.npz (tablero)")


@dataclass
class TimingParams:
    pi_proc_s: float = 0.07
    cam_latency_s: float = 0.04
    uart_baud: int = 115200

    def __post_init__(self) -> None:
        _prov("timing.pi_proc_s", "supuesto", "pipeline ~14 fps")
        _prov("timing.uart_baud", "medido", "PurePursuit.ino Serial2")


@dataclass
class TwinParams:
    vehicle: VehicleParams = field(default_factory=VehicleParams)
    steering: SteeringParams = field(default_factory=SteeringParams)
    motor: MotorParams = field(default_factory=MotorParams)
    encoder: EncoderParams = field(default_factory=EncoderParams)
    gyro: GyroParams = field(default_factory=GyroParams)
    bno: BnoParams = field(default_factory=BnoParams)
    ultrasonic: UltrasonicParams = field(default_factory=UltrasonicParams)
    tof: ToFParams = field(default_factory=ToFParams)
    camera: CameraParams = field(default_factory=CameraParams)
    timing: TimingParams = field(default_factory=TimingParams)

    def __post_init__(self) -> None:
        if os.environ.get("TWIN_CAL_1202") != "1":
            return
        from pathlib import Path
        import json

        profile = json.loads(Path(__file__).with_name("cal_1202.json").read_text())
        # Ablación: TWIN_CAL_1202_ONLY / _SKIP = subcadenas de clave separadas por coma.
        only = [x for x in os.environ.get("TWIN_CAL_1202_ONLY", "").split(",") if x]
        skip = [x for x in os.environ.get("TWIN_CAL_1202_SKIP", "").split(",") if x]
        for key, value in profile.items():
            if (only and not any(x in key for x in only)) or any(x in key for x in skip):
                continue
            group, name = key.split(".")
            if isinstance(value, list):
                value = tuple(tuple(item) if isinstance(item, list) else item for item in value)
            setattr(getattr(self, group), name, value)
            _prov(key, "medido", "TWIN_CAL_1202=1: identificación en lazo abierto, servo nuevo sobre loseta")

    def describe(self) -> list[str]:
        """Líneas para imprimir al arrancar el twin (estilo INVENTED)."""
        lines: list[str] = []
        for key, (kind, note) in sorted(PROVENANCE.items()):
            tag = "MEDIDO" if kind == "medido" else "SUPUESTO"
            lines.append(f"[{tag}] {key}: {note}")
        return lines


def table_wheel_deg(units: float, table: tuple[tuple[float, float], ...]) -> float:
    """Interpolación lineal en la tabla (unidades de servo -> ° de rueda); se queda en el último valor."""
    u0, w0 = table[0]
    for u1, w1 in table[1:]:
        if units <= u1:
            return w0 + (w1 - w0) * (units - u0) / (u1 - u0)
        u0, w0 = u1, w1
    return w0


def wheel_deg_from_servo(servo_deg: float, steering: SteeringParams) -> float:
    """Rueda + = derecha; servo > 90 = izquierda (firmware). servo_deg = posición efectiva
    de las ruedas (ya con el juego, ver Vehicle.wheel_servo_deg)."""
    delta = steering.servo_center_deg - servo_deg
    if delta >= 0.0:
        if steering.table_right:
            return min(table_wheel_deg(delta, steering.table_right), steering.wheel_max_right_deg)
        return min(delta * steering.gain_right / 90.0, steering.wheel_max_right_deg)
    if steering.table_left:
        return -min(table_wheel_deg(-delta, steering.table_left), steering.wheel_max_left_deg)
    return max(delta * steering.gain_left / 90.0, -steering.wheel_max_left_deg)


def max_wheel_deg(steering: SteeringParams) -> float:
    w_min = wheel_deg_from_servo(steering.servo_min_deg, steering)
    w_max = wheel_deg_from_servo(steering.servo_max_deg, steering)
    return max(abs(w_min), abs(w_max))


def forward_speed_mm_s(pwm: float, motor: MotorParams) -> float:
    if motor.forward_curve:
        return table_wheel_deg(pwm, motor.forward_curve)
    v = motor.k_mm_s_per_pwm * (pwm - motor.pwm0)
    if motor.high_pwm_gain_mm_s_per_pwm2 and pwm > motor.high_pwm_knee:
        excess = pwm - motor.high_pwm_knee
        v += motor.high_pwm_gain_mm_s_per_pwm2 * excess * excess
    return v


def steady_speed_mm_s(
    pwm: float,
    wheel_deg: float,
    motor: MotorParams,
    steering: SteeringParams,
) -> float:
    if pwm <= motor.pwm0:
        return 0.0
    v = forward_speed_mm_s(pwm, motor)
    w_max = max_wheel_deg(steering)
    if w_max > 1e-6:
        v *= 1.0 - motor.scrub_coeff * (abs(wheel_deg) / w_max) ** 2
    return max(0.0, v)
