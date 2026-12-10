# pose física al terminar INICIO (primer ACK con est != I), real vs gemelo, por sentido.
# real: ToF (tL/tR/tF/tB, cm o mm según ACK) + yaw del ESP; gemelo: lo mismo del ACK + pose verdadera del trace.
# uso: salida.py real <dirs...>   |  salida.py twin <glob de semillas con trace.csv>
import json, sys, glob, re, statistics as st

K = ("yaw", "od", "tL", "tR", "tF", "tB", "dL", "dR", "dF")


def real(paths):
    out = []
    for p in paths:
        prev = None
        for ln in open(p, errors="ignore"):
            try:
                s = json.loads(ln).get("s") or {}
            except ValueError:
                continue
            a = s.get("ack")
            if not isinstance(a, dict) or "est" not in a:
                continue
            if prev == "I" and a["est"] != "I":
                out.append({"run": p.split("/")[-1][:-11], "dir": a.get("dir"), **{k: a.get(k) for k in K}}); break
            prev = a["est"]
    return out


def twin(dirs):
    out = []
    for d in dirs:
        prev = None
        try:
            f = open(d + "/trace.csv")
        except OSError:
            continue
        import csv
        for r in csv.DictReader(f):
            a = dict(m.groups() for m in re.finditer(r"(\w+)=([^,]+)", r["ack"] or ""))
            est = a.get("est")
            if not est:
                continue
            if prev == "I" and est != "I":
                g = lambda k: float(a[k]) if k in a else None
                out.append({"run": d.split("/")[-1], "dir": a.get("dir"), **{k: g(k) for k in K}, "x": float(r["x"]), "y": float(r["y"]), "h": float(r["heading"])}); break
            prev = est
    return out


def resumen(rows, keys):
    for dr in ("L", "R"):
        z = [r for r in rows if r["dir"] == dr]
        if len(z) < 2:
            continue
        s = f"  dir={dr} n={len(z)}"
        for k in keys:
            v = [float(r[k]) for r in z if r.get(k) is not None]
            if len(v) >= 2:
                s += f" | {k} med {st.median(v):.0f} sd {st.pstdev(v):.0f}"
        print(s)


if __name__ == "__main__":
    rows = real(sys.argv[2:]) if sys.argv[1] == "real" else twin(sys.argv[2:])
    resumen(rows, K + (("x", "y", "h") if sys.argv[1] == "twin" else ()))
    if "-v" in sys.argv[2:3]:
        for r in rows: print(r)
