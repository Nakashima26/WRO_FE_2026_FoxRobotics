"""Tabla por tramo del parking de una corrida (renglones PL/PEV del ESP en orillasNNN_tele.jsonl).

Uso:  python park_tramos.py orillas1047_tele.jsonl [más archivos]

Por cada tramo que corta (evento PEV) dice:
  por     motivo del corte (FRENTE, ATRAS, TH, X MIN, ...)
  v       velocidad del encoder al cortar (mm/s)
  F/B     ToF de enfrente / atrás al cortar (mm) y su edad (ms)
  enc     lo que el encoder avanzó DESPUÉS del corte, hasta que arranca el siguiente tramo (mm)
  acerca  cuánto se acercó de verdad en ese rato a lo que tenía enfrente (yendo adelante: F al corte - Fmin;
          en reversa: B al corte - Bmin), medido con el ToF
  juego   acerca - enc: lo que rodó sin que el encoder lo viera (juego del engrane, patinada, retraso del ToF)
  gira    grados que siguió girando después del corte
  Fmin/Bmin  lo más cerca que quedó adelante/atrás antes del siguiente tramo (0-10 = pegó o casi)
  golpe   pico de aceleración del BNO (mg, sin la media) después del corte; solo con firmware 12-08+
"""
import json
import sys


def leer(fn):
    filas, evs = [], []
    for linea in open(fn, encoding="utf-8"):
        try:
            r = json.loads(linea)
        except ValueError:
            continue
        for e in r.get("esp") or []:
            s = str(e[1])
            p = s.split(",")
            try:
                if s.startswith("PL,") and len(p) >= 19:
                    f = dict(ms=int(p[1]), fase=int(p[2]), tramo=int(p[3]), srv=int(p[4]), dir=int(p[5]), pw=int(p[6]),
                             od=int(p[7]) / 10, v=int(p[8]), th=(int(p[9]) - int(p[10])) / 100,
                             L=int(p[11]), R=int(p[12]), B=int(p[13]), F=int(p[14]),
                             eB=int(p[17]), eF=int(p[18]))
                    if len(p) >= 29:
                        n, axm, axlo, axhi, aym, aylo, ayhi = (int(x) for x in p[22:29])
                        f["acc"] = max(axhi - axm, axm - axlo, ayhi - aym, aym - aylo) if n else None
                    filas.append(f)
                elif s.startswith("PEV,"):
                    evs.append(dict(ms=int(p[1]), fase=int(p[2]), tramo=int(p[3]), por=p[4]))
            except (ValueError, IndexError):
                pass
    return filas, evs


CORTES = ("FRENTE", "ATRAS", "TH", "X MIN", "XS", "T1", "T2", "MM", "TIMEOUT", "ToF ATRAS", "ToF FRENTE",
          "ToF ATRAS recta", "FRENTE tB", "TB", "MAX")


def tabla(fn):
    filas, evs = leer(fn)
    print(f"== {fn}")
    print(" fase/tramo por          v    F(edad)   B(edad)   enc  acerca  juego   gira   Fmin Bmin  golpe")
    for ev in evs:
        if not any(ev["por"] == c or ev["por"].startswith(c + " ") for c in CORTES):
            continue
        antes = [f for f in filas if f["ms"] <= ev["ms"]]
        if not antes:
            continue
        a = antes[-1]
        despues = []
        for f in filas:
            if f["ms"] <= ev["ms"]:
                continue
            if f["pw"] > 0 and despues:
                break   # el motor ya empuja el siguiente tramo
            despues.append(f)
            if f["ms"] - ev["ms"] > 1500:
                break
        if not despues:
            continue
        z = despues[-1]
        enc = abs(z["od"] - a["od"])
        Fs = [f["F"] for f in despues if f["F"] >= 0]
        Bs = [f["B"] for f in despues if f["B"] >= 0]
        acerca = None
        if a["dir"] > 0 and a["F"] >= 0 and Fs:
            acerca = a["F"] - min(Fs)
        elif a["dir"] < 0 and a["B"] >= 0 and Bs:
            acerca = a["B"] - min(Bs)
        acc = [f["acc"] for f in despues if f.get("acc") is not None]

        def n(x):
            return "   -" if x is None else f"{x:4.0f}"
        print(f" {ev['fase']:>3}/{ev['tramo']:<2} {ev['por'][:12]:<12} {a['v']:5d}  {a['F']:4d}({a['eF']:3d}) {a['B']:4d}({a['eB']:3d})"
              f"  {enc:4.0f}  {n(acerca)}   {n(None if acerca is None else acerca - enc)}  {z['th'] - a['th']:+5.1f}"
              f"  {min(Fs) if Fs else -1:4d} {min(Bs) if Bs else -1:4d}  {max(acc) if acc else '-'}")


if __name__ == "__main__":
    for fn in sys.argv[1:]:
        tabla(fn)
