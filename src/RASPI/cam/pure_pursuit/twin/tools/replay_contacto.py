"""Replay físico local de una ventana real, con servo/PWM del ACK en lazo abierto.

Desde src/RASPI/cam, con TWIN_LAYOUT y TWIN_REPLAY_CAL=1:
    python -m pure_pursuit.twin.tools.replay_contacto corrida_tele.jsonl 10.0:10.8

TWIN_CONTACT_PWM_CAP permite probar un tope desde el inicio de la ventana.
TWIN_CONTACT_PWM_MM permite soltarlo tras recorrer esa distancia.
La pose inicial, el servo y los PWM registrados son entradas del
experimento. Este replay no simula las decisiones de visión, ruta ni ESP.
"""

import argparse
import json
import math
import os

from ...wro_field import layout_field
from ..params import TwinParams
from ..vehicle import Vehicle
from ..world import World, collision


def samples(path):
    with open(path, encoding="utf-8") as source:
        t0 = json.loads(next(source))["t"]
        previous_od = None
        for line in source:
            row = json.loads(line)
            state = row.get("s") or {}
            ack = state.get("ack") or {}
            pose = (state.get("map") or {}).get("pose")
            od = ack.get("od")
            if pose is not None and od is not None and od != previous_od:
                previous_od = od
                yield row["t"] - t0, ack, pose


def replay(rows, start, end, world, params, cap, cap_mm=math.inf):
    i = next((i for i, (t, _, _) in enumerate(rows) if i >= 2 and start <= t < end), None)
    if i is None or end > rows[-1][0]:
        raise ValueError("la ventana requiere muestras anteriores y posteriores en la telemetría")
    t, ack, pose = rows[i]
    prior_t, prior_ack, _ = rows[i - 2]
    speed = (ack["od"] - prior_ack["od"]) / (t - prior_t)
    vehicle = Vehicle(params, *pose, v=speed, servo_deg=ack["srv"])
    body = params.vehicle
    distance = 0.0
    print(f"Inicio t={t:.3f} pose={tuple(round(v, 1) for v in pose)} v={speed:.0f} mm/s")
    for (t1, ack, _), (t2, _, _) in zip(rows[i:], rows[i + 1:]):
        if t1 >= end:
            break
        duration = min(t2, end) - t1
        steps = math.ceil(duration / 0.005)
        dt = duration / steps
        for k in range(steps):
            pwm = min(cap, ack["pw"]) if distance < cap_mm else ack["pw"]
            distance += vehicle.step(dt, ack["srv"], pwm, 1).ds_true_mm
            hit = collision(world, vehicle.x, vehicle.y, vehicle.heading_deg,
                            body.length_mm, body.width_mm, body.rear_overhang_mm)
            if hit:
                return hit, t1 + (k + 1) * dt
    return None, end


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry")
    parser.add_argument("window", help="inicio:fin en segundos de telemetría")
    args = parser.parse_args()
    try:
        start, end = map(float, args.window.split(":"))
        cap = float(os.environ.get("TWIN_CONTACT_PWM_CAP", "inf"))
        cap_mm = float(os.environ.get("TWIN_CONTACT_PWM_MM", "inf"))
        if not (0 <= start < end and math.isfinite(end) and cap >= 0 and cap_mm >= 0):
            raise ValueError("se requiere 0 <= inicio < fin y un tope PWM y recorrido no negativos")
        rows = list(samples(args.telemetry))
        world = World(layout_field(os.environ["TWIN_LAYOUT"]))
        hit, t = replay(rows, start, end, world, TwinParams(), cap, cap_mm)
    except (KeyError, ValueError) as exc:
        parser.error(str(exc))
    print(f"{hit or 'sin contacto'} t={t:.3f}")


if __name__ == "__main__":
    main()
