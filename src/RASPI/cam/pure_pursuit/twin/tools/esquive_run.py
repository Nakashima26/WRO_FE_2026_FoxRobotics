"""Esquive tardío (ld=1) por evento, desde un _tele.jsonl.

Uso:  python esquive_run.py orillas832_tele.jsonl [--b 113]

Por cada "[ROUTE] X/Yn Color confirmado tarde (d mm)" de la vuelta 1, desde la confirmación hasta pasar el asiento:
  - cuándo entró/salió ld (esquive tardío) y con qué cte;
  - rueda pedida antes de la ganancia (pre) y la aplicada (rueda), % del tiempo a tope (>= 52°);
  - rueda REAL según el gyro y el encoder: -atan(b·w/v) (gyro + = izquierda). real/aplicada < 1 = subviraje (patina o el servo no llega);
  - velocidad (encoder), cte máximo y tiempo hasta |cte| < 60 mm;
  - distancia mínima del centro del carro al asiento (pose de la Pi) = holgura con la lata.

Cómo leerlo para ajustar (RUTA_TARDE_GANANCIA en el .ino, ROUTE_LATE_DODGE_CTE_MM y ROUTE_LATE_CONF_PWM en carrera.json):
  - holgura baja y rueda aplicada lejos del tope         -> subir RUTA_TARDE_GANANCIA;
  - holgura baja, rueda a tope y real/aplicada < ~0.7     -> patina: bajar ROUTE_LATE_CONF_PWM;
  - ld entra tarde (mucho después de la confirmación)      -> bajar ROUTE_LATE_DODGE_CTE_MM;
  - el carro pasa la ruta y regresa (cte cambia de signo grande) -> bajar la ganancia.
Requiere el RL nuevo (campos ld y pre10); con un RL viejo ld/pre salen 0.
"""
import json
import math
import os
import re
import sys

from volante_run import CAMPOS, EXTRA

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))
from pure_pursuit.digital_map import _seat_world  # noqa: E402


def seat_xy(sec, sid):
    return next((x, y) for name, x, y in _seat_world(sec) if name == sid)


def carga(path):
    t0, poses, eventos, rl = None, [], [], []
    for linea in open(path, encoding="utf-8"):
        try:
            d = json.loads(linea)
        except ValueError:
            continue
        if "hdr" in d:
            t0 = d["t"]
            continue
        s = d.get("s") or {}
        p = (s.get("map") or {}).get("pose")
        if p:
            poses.append((d["t"], p[0], p[1], s.get("tc")))
        for te, e in d.get("ev", []) or []:
            eventos.append((te, e))
        for te, l in d.get("esp", []) or []:
            if not l.startswith("RL,"):
                continue
            q = l.split(",")[1:]
            if len(q) == len(CAMPOS) - len(EXTRA):
                q = q + ["0"] * len(EXTRA)
            if len(q) != len(CAMPOS):
                continue
            r = dict(zip(CAMPOS, q))
            for k in CAMPOS:
                if k != "modo":
                    r[k] = float(r[k])
            r["t"] = te
            rl.append(r)
    rl.sort(key=lambda r: r["ms"])
    out, last = [], None
    for r in rl:
        if r["ms"] != last:
            out.append(r)
            last = r["ms"]
    return t0 or (poses[0][0] if poses else 0.0), poses, eventos, out


def main():
    path = sys.argv[1]
    b = float(sys.argv[sys.argv.index("--b") + 1]) if "--b" in sys.argv else 113.0   # batalla (mm)
    t0, poses, eventos, rl = carga(path)
    tarde = [(te, m.group(1), m.group(2), m.group(3), float(m.group(4))) for te, e in eventos
             for m in [re.search(r"\[ROUTE\] (\w)/(\w\d) (\w+) confirmado tarde \((\d+) mm\)", e)] if m]
    ld_ev = [(te, e) for te, e in eventos if "esquive tardío" in e]
    if not tarde:
        print("sin confirmaciones tardías")
        return
    for tc_, sec, sid, col, dconf in tarde:
        sx, sy = seat_xy(sec, sid)
        # fin del evento: el carro deja atrás el asiento (distancia mínima y luego > +250) o 4 s
        win = [(t, x, y) for t, x, y, _ in poses if tc_ <= t <= tc_ + 4.0]
        dist = [(t, math.hypot(x - sx, y - sy)) for t, x, y in win]
        if not dist:
            continue
        tmin, dmin = min(dist, key=lambda q: q[1])
        tend = next((t for t, d in dist if t > tmin and d > dmin + 250.0), dist[-1][0])
        R = [r for r in rl if tc_ - 0.1 <= r["t"] <= tend]
        print(f"== {sec}/{sid} {col} confirmado tarde a {dconf:.0f} mm, t={tc_ - t0:.2f} s; "
              f"holgura: centro del carro a {dmin:.0f} mm del asiento en t={tmin - t0:.2f} s")
        for te, e in ld_ev:
            if tc_ - 0.1 <= te <= tend:
                print(f"   {te - t0:6.2f} {e.split('] ', 1)[-1]}")
        if not R:
            print("   (sin renglones RL en la ventana)")
            continue
        on = [r for r in R if r["ld"] >= 1]
        print(f"   RL: {len(R)} renglones, ld=1 en {len(on)} ({100 * len(on) / len(R):.0f}%)"
              + (f", primero {on[0]['t'] - tc_:+.2f} s tras confirmar" if on else ""))
        print("      t     ld modo   cte  pre°  rueda°  real°  srv   v mm/s")
        for r in R[::2]:
            v = r["v"]
            real = -math.degrees(math.atan(b * math.radians(r["w10"] / 10.0) / v)) if v > 80 else float("nan")
            print(f"   {r['t'] - t0:6.2f}  {int(r['ld'])}   {r['modo']}  {r['cte']:5.0f} {r['pre10'] / 10:5.1f}  "
                  f"{r['rueda10'] / 10:6.1f} {real:6.1f} {int(r['srv']):4d} {v:6.0f}")
        A = on or R
        rueda = [abs(r["rueda10"]) / 10 for r in A]
        reales = [(abs(math.degrees(math.atan(b * math.radians(r["w10"] / 10.0) / r["v"]))), abs(r["rueda10"]) / 10)
                  for r in A if r["v"] > 150 and abs(r["rueda10"]) > 50]
        ratio = sorted(a / c for a, c in reales)
        print(f"   resumen ({'ld=1' if on else 'toda la ventana'}): rueda med {sorted(rueda)[len(rueda) // 2]:.0f}° "
              f"max {max(rueda):.0f}°, a tope {100 * sum(x >= 52 for x in rueda) / len(rueda):.0f}%; "
              f"real/aplicada med {ratio[len(ratio) // 2]:.2f}" if ratio else "", end="")
        vv = [r["v"] for r in A]
        print(f"; v med {sorted(vv)[len(vv) // 2]:.0f} max {max(vv):.0f} mm/s; |cte| max {max(abs(r['cte']) for r in R):.0f}")


if __name__ == "__main__":
    main()
