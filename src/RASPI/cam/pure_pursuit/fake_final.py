"""Pi falsa para probar el parking de CARRERA sin pista (ESP con PARK_TEST_FINAL = true).

Le dice al ESP lo mismo que la Pi en la ultima recta: modo ruta (rt=1), la pose de arranque (rtx/rty/rth), el cajon
(pka) y una ruta que va de donde pones el carro hacia el carril de la pared. Desde ahi manda el codigo de carrera del ESP
(acercarse a la pared, M2, reversa, replay, acomodo). Sin camara: la pose es solo encoder + BNO.

En casa: la pared exterior y las 2 maderas. El carro paralelo a la pared, a --ext-cm de ella (costado a pared) y con el
eje trasero --antes-mm antes de la cara de la madera 1 (la primera que pasa). Seccion virtual: W.

    sudo systemctl stop wro-runtime; sleep 4
    cd ~/FoxRobotics/src/RASPI/cam && ~/FoxRobotics/.venv/bin/python -m pure_pursuit.fake_final --dir CCW --ext-cm 60
    (boton GO = arranca; Ctrl+C = para)   despues: sudo systemctl start wro-runtime
"""
import argparse
import json
import math
import time
from pathlib import Path

import serial

from . import config as C
from .route_mode import _rv_mando, _stall_far_along
from .wro_field import _barrier_corners, _heading

SEC = "W"   # pared exterior en x = -1500; CCW va hacia -y, CW hacia +y


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", choices=("CCW", "CW"), default="CCW")
    # defaults = orillas1045 (Pi, loc.pose): tc 12 a 69 cm de la pared y ~1 m antes de la madera 1; a ~41 cm de la
    # madera 1 se cierra hacia la pared y a ~10 cm de ella va a 37 cm (ahi arranco el parking: M2 REV avance ext39)
    ap.add_argument("--ext-cm", type=float, default=69.0, help="costado del carro a la pared al arrancar")
    ap.add_argument("--antes-mm", type=float, default=1000.0, help="eje trasero a la cara de la madera 1 al arrancar")
    ap.add_argument("--carril-cm", type=float, default=29.0, help="ext al que la ruta llega")
    ap.add_argument("--giro-antes-mm", type=float, default=420.0, help="a cuanto de la madera 1 la ruta empieza a ir a la pared")
    ap.add_argument("--cambio-mm", type=float, default=400.0, help="mm de recta en que la ruta pasa de --ext-cm a --carril-cm")
    ap.add_argument("--rv", type=float, default=140.0, help="velocidad de la ruta (escala de la Pi, como rv)")
    ap.add_argument("--port", default="/dev/ttyAMA0", help="el del servicio wro-runtime")
    ap.add_argument("--baud", type=int, default=460800, help="PI_BAUD del ESP (carrera.json BAUDRATE)")
    ap.add_argument("--pge", type=int, default=0, help="1 = senal de entrada del cajon verde (como 1045)")

    a = ap.parse_args()

    ccw = a.dir == "CCW"
    hd = _heading(SEC, a.dir)                      # 180 CCW, 0 CW
    fx, fy = math.sin(math.radians(hd)), math.cos(math.radians(hd))
    x_de = lambda ext_cm: -1500.0 + (ext_cm + 6.5) * 10.0   # rutaExtTapeteCm al reves
    pos = lambda al, x: (x, al * fy)               # along = y*fy en W (fx = 0)
    x0 = x_de(a.ext_cm)
    # el ESP saca la seccion de la pose de arranque: el cajon virtual se corre para que el arranque caiga en W (|y| <= |x|)
    for w in sorted(range(0, 2001, 10), key=lambda w: abs(w - 1000)):
        near = min(px * fx + py * fy for b in _barrier_corners(SEC, float(w)) for px, py in b)   # cara de la madera 1
        al0 = near - a.antes_mm
        if abs(al0 * fy) <= abs(x0) - 30.0:
            break
    else:
        raise SystemExit("no cabe: baja --antes-mm o --ext-cm")
    pka = _stall_far_along(SEC, a.dir, float(w))   # along de la madera del cajon mas adelante (alongSalidaMm)
    al_giro = near - a.giro_antes_mm

    # ruta: recta a --ext-cm, rampa en --cambio-mm hacia --carril-cm, y sigue 2 m pasado el cajon
    pts = []
    al = al0 - 300.0
    while al <= pka + 2000.0:
        t = min(1.0, max(0.0, (al - al_giro) / a.cambio_mm))
        pts.append(pos(al, x_de(a.ext_cm + t * (a.carril_cm - a.ext_cm))))
        al += 40.0
    n = len(pts)
    ruta = [f"RTB,{n},40.00"] + [
        f"RTP,{i}," + ",".join(f"{int(round(x))},{int(round(y))}" for x, y in pts[i:i + 10]) for i in range(0, n, 10)
    ] + [f"RTE,{n}"]
    y0 = pos(al0, x0)[1]
    print(f"[fake] {a.dir} park_w {w} pka {pka:.0f} madera1 {near:.0f} arranque along {al0:.0f} (x {x0:.0f} y {y0:.0f}) ruta {n} pts")

    ser = serial.Serial(a.port, a.baud, timeout=0.01)
    out = Path.home() / "FoxRobotics/videos_orillas" / f"final_{time.strftime('%m%d_%H%M%S')}_tele.jsonl"
    log = open(out, "w", encoding="utf-8")
    buf = b""

    def leer():
        nonlocal buf
        buf += ser.read(4096)
        lineas = buf.split(b"\n")
        buf = lineas.pop()
        t = time.time()
        res = [ln.decode("utf-8", "replace").strip() for ln in lineas if ln.strip()]
        if res:
            log.write(json.dumps({"t": t, "esp": [[t, s] for s in res]}) + "\n")
        return res

    gpio = None
    try:
        import RPi.GPIO as GPIO
        gpio = GPIO
        GPIO.setmode(GPIO.BCM)
        GPIO.setup(27, GPIO.OUT)
        GPIO.setup(17, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)
        GPIO.output(27, GPIO.HIGH)
        print("[fake] listo: pica GO")
        while not GPIO.input(17):
            leer()
            time.sleep(0.02)
    except ImportError:
        input("[fake] sin GPIO: Enter = GO")

    for _ in range(3):
        ser.write(b"READY\n")
        time.sleep(0.03)
    for ln in ruta:
        ser.write((ln + "\n").encode())
        time.sleep(0.005)
    # transformacion odometria del ESP -> tapete con su pose actual (px, py, yaw del ACK) = arranque
    tf = None
    v2 = "V2,obs=+0.000,turn=0,state=pp_follow,prio=0,mem=0,pp=1"
    rv = _rv_mando(a.rv)
    print(f"[fake] GO -> log {out}")
    try:
        while True:
            for ln in leer():
                if tf is None and ln.startswith("ACK:V2"):
                    k = dict(p.split("=", 1) for p in ln[7:].split(",") if "=" in p)
                    px, py, yaw = float(k["px"]), float(k["py"]), float(k["yaw"])
                    if abs(px) > 100 or abs(py) > 100:
                        continue   # ACK de antes de que el ESP ponga su pose en 0 (PARK_TEST_FINAL)
                    th = hd + yaw   # rumbo del carro en el tapete = rth - anguloTotal
                    F = (math.sin(math.radians(th)), math.cos(math.radians(th)))
                    L = (-F[1], F[0])
                    tf = (x0 - px * F[0] - py * L[0], y0 - px * F[1] - py * L[1], th)
                    print(f"[fake] ancla px {px:.0f} py {py:.0f} yaw {yaw:.1f} -> rtx {tf[0]:.0f} rty {tf[1]:.0f} rth {th:.2f}")
            s = v2
            if tf is not None:
                s += f",rt=1,rtx={tf[0]:.1f},rty={tf[1]:.1f},rth={tf[2]:.3f},pka={pka:.0f},rv={rv}"
                if a.pge:
                    s += ",pge=1"
            ser.write((s + "\n").encode())
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        log.close()
        if gpio:
            gpio.output(27, gpio.LOW)
            gpio.cleanup()
        print(f"[fake] fin, log {out}")


if __name__ == "__main__":
    main()
