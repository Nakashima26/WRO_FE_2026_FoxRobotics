# curvatura (°/m = dyaw/dod) vs servo del ACK, real vs gemelo, con el retardo servo->curvatura que mejor ajusta.
# uso: curv.py TAG modo [runs]
import json, sys, glob, re, csv, statistics as st
P = "/Users/jesse/fox-coord.noindex/paridad.noindex"


def acks_real(n):
    out = []
    for ln in open(f"/Users/jesse/fox-coord.noindex/runs_1209/orillas{n}_tele.jsonl", errors="ignore"):
        try:
            s = json.loads(ln).get("s") or {}
        except ValueError:
            continue
        a = s.get("ack")
        if isinstance(a, dict) and a.get("od") is not None and a.get("est"):
            out.append((s["t"], a["est"], float(a["srv"]), float(a["yaw"]), float(a["od"]), int(a.get("tc", 0))))
    return out


def acks_twin(d):
    out, prev = [], None
    for r in csv.DictReader(open(d + "/trace.csv")):
        if r["ack"] == prev:
            continue
        prev = r["ack"]
        a = dict(m.groups() for m in re.finditer(r"(\w+)=([^,]+)", r["ack"] or ""))
        try:
            out.append((float(r["t"]), a["est"], float(a["srv"]), float(a["yaw"]), float(a["od"]), int(float(a.get("tc", 0)))))
        except (KeyError, ValueError):
            pass
    return out


def samples(A, lag):
    """(servo lag s antes, curvatura °/m, v mm/s) cada ~100 mm de od, solo est S/C/R adelante."""
    out, j = [], 0
    for i in range(1, len(A)):
        t, est, srv, yaw, od, tc = A[i]
        # ventana: hacia atrás hasta 80 mm de od
        k = i
        while k > 0 and od - A[k - 1][4] < 80:
            k -= 1
        if k == i or k == 0 or est not in ("S",) or A[k][1] != "S":
            continue
        dod = od - A[k - 1][4]; dt = t - A[k - 1][0]
        if dod < 60 or dt <= 0:
            continue
        dy = (yaw - A[k - 1][3] + 180) % 360 - 180
        tm = (t + A[k - 1][0]) / 2 - lag
        while j < len(A) - 1 and A[j + 1][0] <= tm:
            j += 1
        while j > 0 and A[j][0] > tm:
            j -= 1
        out.append((A[j][2], 1000 * dy / dod, dod / dt))
    return out


def corr(S):
    xs, ys = [s[0] for s in S], [s[1] for s in S]
    mx, my = st.mean(xs), st.mean(ys)
    sx = sum((x - mx) ** 2 for x in xs) ** .5; sy = sum((y - my) ** 2 for y in ys) ** .5
    return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / (sx * sy)


def rep(name, AA):
    best = max((abs(corr([s for A in AA for s in samples(A, l / 1000)])), l) for l in range(0, 401, 20))
    S = [s for A in AA for s in samples(A, best[1] / 1000)]
    print(f"{name}: retardo servo->curvatura {best[1]} ms (r={best[0]:.3f}), n={len(S)}")
    for a, b in ((0, 15), (15, 35), (35, 55), (55, 70), (70, 80), (80, 95), (95, 115), (115, 135), (135, 160), (160, 181)):
        z = [s for s in S if a <= s[0] < b and s[2] > 250]
        if len(z) >= 8:
            print(f"   srv {a:3d}-{b:3d} n={len(z):4d} curv med {st.median(s[1] for s in z):+6.0f} °/m  (R {abs(57296/st.median(s[1] for s in z)) if abs(st.median(s[1] for s in z))>1 else 0:5.0f} mm)  v {st.median(s[2] for s in z):4.0f}")


if __name__ == "__main__":
    TAG, MODE = sys.argv[1], sys.argv[2]
    runs = sys.argv[3].split(",") if len(sys.argv) > 3 else ["1109", "1110", "1111", "1112", "1113", "1114", "1115", "1117", "1118", "1119", "1120", "1121"]
    for grp, rr in (("CCW", [r for r in runs if r in ("1109", "1110", "1111", "1112", "1113", "1121")]), ("CW", [r for r in runs if r in ("1114", "1115", "1117", "1118", "1119", "1120")])):
        rep(f"REAL {grp}", [acks_real(n) for n in rr])
        rep(f"GEMELO {TAG} {MODE} {grp}", [acks_twin(d) for n in rr for d in glob.glob(f"{P}/{TAG}/{n}_{MODE}_1")])
