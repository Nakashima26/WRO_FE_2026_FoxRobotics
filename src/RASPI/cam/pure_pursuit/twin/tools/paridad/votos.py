# error de los votos DMVOTO contra el asiento verdadero (acomodo), real vs gemelo, por distancia fwd.
# uso: votos.py TAG modo   -> tabla por banda de fwd: n, error de rango (mm, + = más lejos), error lateral, % votos que caen en otro asiento
import json, re, glob, math, sys, statistics as st
sys.path.insert(0, "/Users/jesse/fox-coord.noindex/wt_paridad/src/RASPI/cam")
P = "/Users/jesse/fox-coord.noindex/paridad.noindex"
RE = re.compile(r"\[DMVOTO\] tc=(\d+) (\w)/(\w\d) ([RG]) (\w+) d=(\d+).*?fwd=(-?\d+) lat=(-?\d+) w=\((-?\d+),(-?\d+)\) pose=\((-?\d+),(-?\d+),(-?\d+)\)")
OUT = 1500.0
_FIRST, _SECOND, _LEFT, _MID, _RIGHT = None, None, None, None, None


V = {"_FIRST": 400.0, "_SECOND": 600.0, "_LEFT": 1000.0, "_MID": 1500.0, "_RIGHT": 2000.0, "OUTER_HALF_MM": 1500.0}
SEATS = {"T4": ("_FIRST", "_LEFT"), "X2": ("_FIRST", "_MID"), "T3": ("_FIRST", "_RIGHT"), "T2": ("_SECOND", "_LEFT"), "X1": ("_SECOND", "_MID"), "T1": ("_SECOND", "_RIGHT")}


def s2w(sec, h, w):
    O = V["OUTER_HALF_MM"]
    return {"N": (w - O, O - h), "S": (O - w, h - O), "E": (O - h, O - w), "W": (h - O, w - O)}[sec]


def truth(layout):
    out = []
    for it in layout.split()[3].split(","):
        ss, c = it.split(":"); sec, seat = ss.split("/")
        h, w = SEATS[seat]; out.append((c, *s2w(sec, V[h], V[w])))
    return out


def votes(lines, tr):
    res = []
    for ln in lines:
        m = RE.search(ln)
        if not m:
            continue
        col, wx, wy, px, py = m[4], *map(float, (m[9], m[10], m[11], m[12]))
        fwd = float(m[7])
        c = [(math.hypot(wx - x, wy - y), x, y) for cc, x, y in tr if cc == col]
        if not c:
            continue
        dd, tx, ty = min(c)
        if dd > 450:
            continue
        r = math.hypot(tx - px, ty - py); ux, uy = (tx - px) / r, (ty - py) / r
        ex, ey = wx - tx, wy - ty
        res.append((fwd, ex * ux + ey * uy, -ex * uy + ey * ux, dd, abs(math.degrees(math.atan2(float(m[8]), fwd))), float(m[8])))
    return res


def tabla(name, vs):
    print(name)
    for sg in (1, -1):  # por lado (lat de la cámara): un giro (roll) hace un lado más lejos y el otro más cerca
        for a, b in ((15, 40),):
            z = [v for v in vs if a <= v[4] < b and v[0] >= 1100 and (v[5] > 0) == (sg > 0)]
            if len(z) >= 5:
                print(f"  lat{'+' if sg > 0 else '-'} ang {a}-{b}° fwd>=1100 n={len(z):4d} rango med {st.median(v[1] for v in z):+5.0f} |err| med {st.median(v[3] for v in z):4.0f} >200: {100*sum(v[3]>200 for v in z)/len(z):3.0f}%")
    for a, b in ((0, 10), (10, 20), (20, 28), (28, 35), (35, 60)):
        z = [v for v in vs if a <= v[4] < b and v[0] > 500]
        if len(z) >= 5:
            print(f"  ang {a:2d}-{b:2d}° (fwd>500) n={len(z):4d} rango med {st.median(v[1] for v in z):+5.0f} lat med {st.median(v[2] for v in z):+5.0f} |err| med {st.median(v[3] for v in z):4.0f} p75 {sorted(v[3] for v in z)[3*len(z)//4]:4.0f}  >200: {100*sum(v[3]>200 for v in z)/len(z):3.0f}%")
    for a, b in ((0, 500), (500, 800), (800, 1100), (1100, 1400), (1400, 2500)):
        z = [v for v in vs if a <= v[0] < b]
        if len(z) < 5:
            continue
        print(f"  fwd {a:4d}-{b:4d} n={len(z):4d} rango med {st.median(v[1] for v in z):+5.0f} p25/p75 {sorted(v[1] for v in z)[len(z)//4]:+5.0f}/{sorted(v[1] for v in z)[3*len(z)//4]:+5.0f}  lat med {st.median(v[2] for v in z):+5.0f}  |err| med {st.median(v[3] for v in z):4.0f}")


if __name__ == "__main__":
    TAG, MODE = sys.argv[1], sys.argv[2]
    real, twin = [], []
    for p in sorted(glob.glob(f"{P}/real/*.json")):
        R = json.load(open(p)); n = p.split("/")[-1][:-5]; tr = truth(R["layout"])
        ev = []
        for ln in open(f"/Users/jesse/fox-coord.noindex/runs_1209/orillas{n}_tele.jsonl", errors="ignore"):
            try:
                ev += [e for _, e in json.loads(ln).get("ev", [])]
            except ValueError:
                pass
        real += votes(ev, tr)
        for d in glob.glob(f"{P}/{TAG}/{n}_{MODE}_*"):
            twin += votes(open(d + "/pi.log", errors="ignore"), tr)
    tabla("REAL", real); tabla(f"GEMELO {TAG} {MODE}", twin)
