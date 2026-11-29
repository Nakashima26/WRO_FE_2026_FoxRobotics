"""Lee el log del parking (PL / PEV del ESP) de un orillasNNN_tele.jsonl.

Uso (en la Pi o con el archivo copiado):
    python3 plog.py ~/FoxRobotics/videos_orillas/orillas460_tele.jsonl [--csv salida.csv]

Imprime: muestras / huecos / perdidos, eventos (PEV) y un resumen por tramo
(mm, giro BNO, radio = mm / giro, ToF al inicio y al final, rodada tras el corte).
"""
import json
import math
import sys

PL_CAMPOS = ["ms", "fase", "tramo", "srv", "dir", "pwm", "od", "v", "yaw", "ref",
             "tL", "tR", "tB", "tF", "aL", "aR", "aB", "aF", "perd", "pared", "integ"]
PEV_CAMPOS = ["ms", "fase", "tramo", "motivo", "od", "yaw", "tL", "tR", "tB", "tF", "v"]


def leer(path):
    pl, pev = [], []
    for linea in open(path, encoding="utf-8"):
        try:
            j = json.loads(linea)
        except ValueError:
            continue
        for _t, l in j.get("esp") or []:
            p = l.strip().split(",")
            if p[0] == "PL" and len(p) in (len(PL_CAMPOS) - 1, len(PL_CAMPOS) + 1):
                d = {k: 0 for k in PL_CAMPOS}
                d.update({k: int(v) for k, v in zip(PL_CAMPOS, p[1:])})
                d["od"] /= 10.0; d["yaw"] /= 100.0; d["ref"] /= 100.0
                pl.append(d)
            elif p[0] == "PEV" and len(p) == len(PEV_CAMPOS) + 1:
                d = dict(zip(PEV_CAMPOS, p[1:]))
                for k in PEV_CAMPOS:
                    if k != "motivo":
                        d[k] = int(d[k])
                d["od"] /= 10.0; d["yaw"] /= 100.0
                pev.append(d)
    pl.sort(key=lambda d: d["ms"])
    pev.sort(key=lambda d: d["ms"])
    return pl, pev


def main():
    if len(sys.argv) < 2:
        print(__doc__); return
    pl, pev = leer(sys.argv[1])
    if not pl:
        print("sin renglones PL (firmware sin PARK_PLOG o la grabacion no estaba)"); return
    dts = [b["ms"] - a["ms"] for a, b in zip(pl, pl[1:])]
    huecos = [d for d in dts if d > 60]
    print(f"PL {len(pl)} muestras, dt mediana {sorted(dts)[len(dts)//2]} ms, huecos >60 ms: {len(huecos)}"
          f" (max {max(dts) if dts else 0}), perdidos ESP {pl[-1]['perd']}")
    t0 = pl[0]["ms"]
    print("\nEVENTOS")
    for e in pev:
        print(f"  {(e['ms']-t0)/1000:6.2f}s fase {e['fase']:2d} tramo {e['tramo']:2d} {e['motivo']:<18s} od {e['od']:7.1f}"
              f" yaw {e['yaw']:6.2f} v {e['v']:4d}  L {e['tL']:4d} R {e['tR']:4d} B {e['tB']:4d} F {e['tF']:4d}")
    # tramos = bloques con (fase, tramo) constante
    print("\nTRAMOS (mov = con pwm > 0)")
    bloques = []
    for d in pl:
        k = (d["fase"], d["tramo"])
        if not bloques or bloques[-1][0] != k:
            bloques.append([k, []])
        bloques[-1][1].append(d)
    for (fase, tramo), ds in bloques:
        mov = [d for d in ds if d["pwm"] > 0]
        a, b = ds[0], ds[-1]
        mm = b["od"] - a["od"]; giro = b["yaw"] - a["yaw"]
        r = abs(mm) / abs(math.radians(giro)) if abs(giro) > 3 else float("nan")
        rod = ""
        if mov:
            u = mov[-1]
            rod = f" rodada tras corte {b['od']-u['od']:+5.1f} mm {b['yaw']-u['yaw']:+5.2f} deg"
        srvs = sorted({d["srv"] for d in mov}) if mov else sorted({d["srv"] for d in ds})
        print(f"  fase {fase:2d} tramo {tramo:2d} {(b['ms']-a['ms'])/1000:5.2f}s srv {srvs[:4]} od {mm:+7.1f} giro {giro:+6.2f}"
              f" R {r:6.0f}  B {a['tB']:4d}->{b['tB']:4d} F {a['tF']:4d}->{b['tF']:4d} R {a['tR']:4d}->{b['tR']:4d}{rod}")
    if "--csv" in sys.argv:
        out = sys.argv[sys.argv.index("--csv") + 1]
        with open(out, "w", encoding="utf-8") as f:
            f.write(",".join(PL_CAMPOS) + "\n")
            for d in pl:
                f.write(",".join(str(d[k]) for k in PL_CAMPOS) + "\n")
        print(f"\nCSV: {out}")


if __name__ == "__main__":
    main()
