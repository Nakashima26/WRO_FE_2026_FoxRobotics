# distancia a la isla (mm) a mitad de cada recta (|coord a lo largo|<300) por vuelta-tramo tc, real (loc.pose) vs gemelo (pose verdadera).
# uso: esquina.py TAG1,TAG2 [modo]
import json, csv, re, sys, glob, statistics as st
P = "/Users/jesse/fox-coord.noindex/paridad.noindex"


def isla(x, y):
    # recta: la coordenada lateral es la de mayor |.|; distancia a la isla = |lat| - 500
    if abs(x) < 300 and abs(y) > 500:
        return ("N" if y > 0 else "S"), abs(y) - 500
    if abs(y) < 300 and abs(x) > 500:
        return ("E" if x > 0 else "W"), abs(x) - 500
    return None, None


def agg(pts):
    d = {}
    for tc, x, y in pts:
        s, v = isla(x, y)
        if s and tc < 8:
            d.setdefault((tc, s), []).append(v)
    return {k: round(st.median(v)) for k, v in d.items() if len(v) >= 2}


def real(n):
    pts = []
    for ln in open(f"/Users/jesse/fox-coord.noindex/runs_1209/orillas{n}_tele.jsonl", errors="ignore"):
        try:
            s = json.loads(ln).get("s") or {}
        except ValueError:
            continue
        a, l = s.get("ack"), s.get("loc")
        if isinstance(a, dict) and isinstance(l, dict) and a.get("est") == "S":
            pts.append((int(a.get("tc", 0)), l["pose"][0], l["pose"][1]))
    return agg(pts)


def twin(d):
    pts = []
    for r in csv.DictReader(open(d + "/trace.csv")):
        a = dict(m.groups() for m in re.finditer(r"(\w+)=([^,]+)", r["ack"] or ""))
        if a.get("est") == "S":
            pts.append((int(float(a.get("tc", 0))), float(r["x"]), float(r["y"])))
    return agg(pts)


tags = sys.argv[1].split(","); mode = sys.argv[2] if len(sys.argv) > 2 else "nom"
for p in sorted(glob.glob(f"{P}/real/*.json")):
    n = p.split("/")[-1][:-5]; R = json.load(open(p))
    rr = real(n)
    tt = {t: twin(f"{P}/{t}/{n}_{mode}_1") for t in tags if glob.glob(f"{P}/{t}/{n}_{mode}_1/trace.csv")}
    keys = sorted(set(rr) | {k for v in tt.values() for k in v})
    print(n, R["layout"].split()[0], " ".join(f"tc{k[0]}{k[1]}:{rr.get(k,'-')}|" + "|".join(str(tt[t].get(k, '-')) for t in tt) for k in keys))
