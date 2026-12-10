# tabla real vs gemelo por corrida (mediana de ruidos). uso: tabla.py TAG [modos=nom,cal]
import json, sys, glob, os, statistics as st, subprocess
P = "/Users/jesse/fox-coord.noindex/paridad.noindex"
TOOL = "/Users/jesse/fox-coord.noindex/wt_paridad/src/RASPI/cam/pure_pursuit/twin/tools/paridad_runs.py"
TAG = sys.argv[1]; MODES = (sys.argv[2] if len(sys.argv) > 2 else "nom,cal").split(",")
RUNS = sorted(os.path.basename(p)[:-5] for p in glob.glob(f"{P}/real/*.json"))
SRC = ("sin_ver", "tarde", "perfil", "tof_isla")


def tw(d):
    c = d + "/m.json"
    if not os.path.exists(c):
        if not os.path.exists(d + "/stop.json"):
            return None
        open(c, "w").write(subprocess.run([sys.executable, TOOL, "twin", d], capture_output=True, text=True).stdout)
    return json.load(open(c))


def med(xs):
    xs = [x for x in xs if x is not None]
    return round(st.median(xs), 2) if xs else None


def rvs(rv, tcs):
    return {s: round(sum(rv.get(str(t), rv.get(t, {})).get(s, 0) for t in tcs), 1) for s in SRC}


out, match = [], {m: 0 for m in MODES}
for run in RUNS:
    R = json.load(open(f"{P}/real/{run}.json"))
    rl = R["laps"] + [None] * (3 - len(R["laps"]))
    row = {"run": run, "dir": R["layout"].split()[0], "real": {"laps": rl, "crash": R["crash"], "rv1": rvs(R["rv"], range(4)) if R["rv"] else None,
                                                                  "rv_tc": {t: R["rv"].get(str(t), {}).get("sin_ver", 0) for t in (1, 2, 3)} if R["rv"] else None, "dmap": R["dmap"]}}
    for m in MODES:
        T = [t for t in (tw(d) for d in sorted(glob.glob(f"{P}/{TAG}/{run}_{m}_*"))) if t]
        if not T:
            continue
        laps = [med([t["laps"][i] if len(t["laps"]) > i else None for t in T]) for i in range(3)]
        nf = sum(1 for t in T if t["crash"])
        whys = [f"{t['crash'].get('why')}:{t['crash'].get('obj')}@{t['crash'].get('t')}" for t in T if t["crash"]]
        ok_t = [t for t in T if not t["crash"]]
        rv1 = {s: med([rvs(t["rv"], range(4))[s] for t in T]) for s in SRC}
        rv_tc = {tc: med([t["rv"].get(str(tc), {}).get("sin_ver", 0) for t in T]) for tc in (1, 2, 3)}
        dm = {}
        for k in R["dmap"]:
            dm[k] = med([t["dmap"][k][0] if k in t["dmap"] else None for t in T])
        dm_miss = {k: sum(1 for t in T if k not in t["dmap"]) for k in R["dmap"]}
        real_crash = R["crash"] is not None
        twin_crash = nf * 2 > len(T)
        lap_ok = all(a is None or b is None or abs(a - b) <= 1.0 for a, b in zip(rl, laps)) and (real_crash or None not in laps)
        ok = (real_crash == twin_crash) and (real_crash or lap_ok)
        match[m] += ok
        row[m] = {"n": len(T), "fallas": nf, "whys": whys, "laps": laps, "rv1": rv1, "rv_tc": rv_tc, "dmap": dm, "dmap_falta": dm_miss, "coincide": ok}
    out.append(row)
json.dump(out, open(f"{P}/tabla_{TAG}.json", "w"), indent=1)


def f(x):
    return "-" if x is None else f"{x:.1f}"


print(f"| run | dir | real V1/V2/V3 | real choque | " + " | ".join(f"{m} V1/V2/V3 | {m} fallas | {m} ok" for m in MODES) + " |")
print("|" + "---|" * (4 + 3 * len(MODES)))
for r in out:
    rr = r["real"]; c = rr["crash"]
    s = f"| {r['run']} | {r['dir']} | {'/'.join(f(x) for x in rr['laps'])} | {'tc%d %.0fs' % (c['tc'], c['t']) if c else 'no'} |"
    for m in MODES:
        if m in r:
            x = r[m]; s += f" {'/'.join(f(v) for v in x['laps'])} | {x['fallas']}/{x['n']} {';'.join(x['whys'][:2])} | {'SI' if x['coincide'] else '**NO**'} |"
    print(s)
print("coinciden:", {m: f"{v}/{len(out)}" for m, v in match.items()})
print("\n| run | real sin_ver tc1/2/3 | " + " | ".join(f"{m} sin_ver tc1/2/3" for m in MODES) + " | real V1 sin_ver/tarde/perfil/tof_isla | " + " | ".join(f"{m} V1 s/t/p/ti" for m in MODES) + " |")
print("|" + "---|" * (3 + 2 * len(MODES)))
for r in out:
    rr = r["real"]
    s = f"| {r['run']} | {'/'.join(f(rr['rv_tc'][t]) for t in (1,2,3)) if rr['rv_tc'] else '-'} |"
    for m in MODES:
        s += f" {'/'.join(f(r[m]['rv_tc'][t]) for t in (1,2,3))} |" if m in r else " - |"
    s += f" {'/'.join(f(rr['rv1'][k]) for k in SRC) if rr['rv1'] else '-'} |"
    for m in MODES:
        s += f" {'/'.join(f(r[m]['rv1'][k]) for k in SRC)} |" if m in r else " - |"
    print(s)
print("\nconfirmación por señal (s desde INICIO): real | " + " | ".join(MODES) + "  (faltan = semillas que nunca la confirman)")
for r in out:
    rr = r["real"]
    items = []
    for k, (t, c) in rr["dmap"].items():
        items.append(f"{k}{c} {t:.1f}|" + "|".join(f"{f(r[m]['dmap'][k])}" + (f"(-{r[m]['dmap_falta'][k]})" if r[m]['dmap_falta'][k] else "") for m in MODES if m in r))
    print(f"- {r['run']}: " + ", ".join(items))
