"""Log del volante en modo RUTA (líneas RL del ESP, rama ruta-seguimiento) desde un _tele.jsonl.

Uso:  python volante_run.py orillas723_tele.jsonl [t0:t1] [--csv salida.csv]

Sin rango: resumen por vuelta (tc) — rms del error lateral, cuánto aporta cada término al volante y
los "jalones" (cambio de servo >= 60 unidades en <= 0.2 s) con el término que lo explica.
Con rango t0:t1 (s desde el primer RL): tabla renglón por renglón.

Columnas RL (ver rutaLogDiag en PurePursuitCarrera.ino):
  ms,modo,tc,x,y,h10,cte,look,i,pp10,isla10,refl10,rueda10,panic,srv,v,w10,tL,tR,perdidas[,ld,pre10]
"""
import json
import math
import sys

CAMPOS = ["ms", "modo", "tc", "x", "y", "h10", "cte", "look", "i", "pp10", "isla10", "refl10",
          "rueda10", "panic", "srv", "v", "w10", "tL", "tR", "perd", "ld", "pre10"]
EXTRA = ["ld", "pre10"]   # 2026-12-03: ld = esquive tardío activo, pre10 = rueda antes de RUTA_TARDE_GANANCIA (x10)


def carga(path):
    filas = []
    for linea in open(path, encoding="utf-8"):
        try:
            d = json.loads(linea)
        except ValueError:
            continue
        for _t, l in d.get("esp", []) or []:
            if not l.startswith("RL,"):
                continue
            p = l.split(",")[1:]
            if len(p) == len(CAMPOS) - len(EXTRA):
                p = p + ["0"] * len(EXTRA)          # RL viejo (antes del esquive tardío)
            if len(p) != len(CAMPOS):
                continue
            r = dict(zip(CAMPOS, p))
            for k in CAMPOS:
                if k != "modo":
                    r[k] = float(r[k])
            filas.append(r)
    filas.sort(key=lambda r: r["ms"])
    # sin duplicados (la Pi puede re-enviar el mismo renglón en dos frames)
    out, last = [], None
    for r in filas:
        if r["ms"] != last:
            out.append(r)
            last = r["ms"]
    return out


def rms(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else 0.0


def resumen(F):
    t0 = F[0]["ms"]
    print(f"{len(F)} renglones RL, {(F[-1]['ms'] - t0) / 1000:.1f} s, perdidos {int(F[-1]['perd'])}")
    print("tc   n  rms_cte  max|cte|  |pp|°  |isla|°  |refl|°  |panic|u  modoP%")
    for tc in sorted({int(r["tc"]) for r in F}):
        G = [r for r in F if int(r["tc"]) == tc]
        E = [r for r in G if r["modo"] == "E"]
        if not G:
            continue
        print("%2d %4d  %6.0f  %7.0f  %5.1f  %6.1f  %6.1f  %7.1f  %5.0f" % (
            tc, len(G), rms([r["cte"] for r in E]), max((abs(r["cte"]) for r in E), default=0),
            sum(abs(r["pp10"]) for r in E) / 10 / max(len(E), 1),
            sum(abs(r["isla10"]) for r in E) / 10 / max(len(E), 1),
            sum(abs(r["refl10"]) for r in E) / 10 / max(len(E), 1),
            sum(abs(r["panic"]) for r in G) / len(G),
            100 * (len(G) - len(E)) / len(G)))
    print("\njalones (servo cambia >= 60 u en <= 0.2 s):")
    ultimo = -1e9
    for k in range(1, len(F)):
        a = F[k]
        if a["ms"] - ultimo <= 200:
            continue
        for j in range(k - 1, -1, -1):
            b = F[j]
            if a["ms"] - b["ms"] > 200:
                break
            if abs(a["srv"] - b["srv"]) >= 60:
                d = {"pp": (a["pp10"] - b["pp10"]) / 10, "isla": (a["isla10"] - b["isla10"]) / 10,
                     "refl": (a["refl10"] - b["refl10"]) / 10, "panic(u)": a["panic"] - b["panic"]}
                # salto de pose = lo que se movió de más respecto a lo que avanzó por el encoder
                salto = abs(math.hypot(a["x"] - b["x"], a["y"] - b["y"])
                            - abs(a["v"] + b["v"]) / 2 * (a["ms"] - b["ms"]) / 1000)
                causa = max(d, key=lambda q: abs(d[q]))
                print("  t=%6.2f tc=%d srv %3.0f->%3.0f  cte %+4.0f->%+4.0f  pose salta %3.0f mm  modo %s->%s  "
                      "Δpp %+5.1f Δisla %+4.1f Δrefl %+4.1f Δpanic %+3.0f  => %s" % (
                          (a["ms"] - t0) / 1000, a["tc"], b["srv"], a["srv"], b["cte"], a["cte"], salto,
                          b["modo"], a["modo"], d["pp"], d["isla"], d["refl"], d["panic(u)"],
                          "MODO" if a["modo"] != b["modo"] else ("POSE" if salto > 60 else causa)))
                ultimo = a["ms"]
                break


def tabla(F, t0s, t1s):
    t0 = F[0]["ms"]
    print("   t     tc modo    x     y      h    cte look    pp  isla  refl rueda panic srv     v     w    tL   tR")
    for r in F:
        t = (r["ms"] - t0) / 1000
        if t0s <= t <= t1s:
            print("%6.2f %3d  %s  %5.0f %5.0f %6.1f %+5.0f %4.0f %+5.1f %+5.1f %+5.1f %+5.1f %+4.0f %3.0f %5.0f %+6.1f %5.0f %4.0f" % (
                t, r["tc"], r["modo"], r["x"], r["y"], r["h10"] / 10, r["cte"], r["look"], r["pp10"] / 10,
                r["isla10"] / 10, r["refl10"] / 10, r["rueda10"] / 10, r["panic"], r["srv"], r["v"],
                r["w10"] / 10, r["tL"], r["tR"]))


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    F = carga(args[0])
    if not F:
        print("sin renglones RL (¿firmware sin el log o Pi sin el filtro de wro_runtime.py?)")
        return
    if "--csv" in sys.argv:
        out = sys.argv[sys.argv.index("--csv") + 1]
        with open(out, "w", encoding="utf-8") as f:
            f.write(",".join(CAMPOS) + "\n")
            for r in F:
                f.write(",".join(str(r[k]) for k in CAMPOS) + "\n")
        print("csv:", out)
    if len(args) > 1 and ":" in args[1]:
        a, b = args[1].split(":")
        tabla(F, float(a), float(b))
    else:
        resumen(F)


if __name__ == "__main__":
    main()
