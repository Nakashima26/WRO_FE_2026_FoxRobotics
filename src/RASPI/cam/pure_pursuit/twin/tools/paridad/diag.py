# esquinas en vuelta 1-2: al cruzar la bisectriz de cada esquina, rumbo y distancia a la esquina de la isla. real (loc.pose) vs gemelo (pose verdadera)
# uso: diag.py TAG1,TAG2 [runs]
import json, csv, re, sys, glob, math
P = "/Users/jesse/fox-coord.noindex/paridad.noindex"


def cruces(pts):
    out = []
    for (t0, x0, y0, h0), (t1, x1, y1, h1) in zip(pts, pts[1:]):
        for sx, sy, nm in ((1, -1, "SE"), (-1, -1, "SW"), (-1, 1, "NW"), (1, 1, "NE")):
            # bisectriz: x*sx == y*sy con ambos > 500
            f0, f1 = x0 * sx - y0 * sy, x1 * sx - y1 * sy
            if f0 * f1 < 0 and x1 * sx > 300 and y1 * sy > 300:
                r = math.hypot(x1 - 500 * sx, y1 - 500 * sy)
                out.append(f"{nm}:{r:.0f}/{h1 % 360:.0f}")
    return out


def real(n):
    pts = []
    for ln in open(f"/Users/jesse/fox-coord.noindex/runs_1209/orillas{n}_tele.jsonl", errors="ignore"):
        try:
            s = json.loads(ln).get("s") or {}
        except ValueError:
            continue
        a, l = s.get("ack"), s.get("loc")
        if isinstance(a, dict) and isinstance(l, dict) and a.get("est") == "S" and int(a.get("tc", 0)) < 8:
            pts.append((s["t"], *l["pose"]))
    return cruces(pts)


def twin(d):
    pts = []
    for r in csv.DictReader(open(d + "/trace.csv")):
        a = dict(m.groups() for m in re.finditer(r"(\w+)=([^,]+)", r["ack"] or ""))
        if a.get("est") == "S" and int(float(a.get("tc", 0))) < 8:
            pts.append((float(r["t"]), float(r["x"]), float(r["y"]), float(r["heading"])))
    return cruces(pts[::5])


tags = sys.argv[1].split(",")
runs = sys.argv[2].split(",") if len(sys.argv) > 2 else ["1114", "1115", "1117", "1118", "1119", "1120"]
for n in runs:
    print(n, "real", " ".join(real(n)))
    for t in tags:
        for d in glob.glob(f"{P}/{t}/{n}_nom_1"):
            print(n, t, " ".join(twin(d)))
