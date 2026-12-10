"""Paridad real vs gemelo por corrida: mismas métricas de la corrida real (tele + log de la Pi) y de cada semilla del gemelo.
uso: paridad_runs.py real orillasNNN_tele.jsonl logNNNN.txt     -> JSON (acomodo TWIN_LAYOUT, vueltas, choque, RVSRC, DMAP)
     paridad_runs.py twin <dir_semilla>                         -> JSON (pi.log con TWIN_LOG_T=1 + stop.json del runner)
Tiempos relativos al [INICIO] en los dos (el real arranca su log ahí)."""
import json, re, sys

SEAT = re.compile(r"\[DMAP\] ([NSEW])/([TX]\d) (Red|Green)(?! SOLTADA)")
RV = re.compile(r"\[RVSRC\] tc=(\d+) ([\d.]+)s(.*)")


def log_metrics(timed_lines):
    """timed_lines: (t, línea). Devuelve primera confirmación por asiento y segundos por fuente de tope por tc."""
    t_ini, dmap, rv = None, {}, {}
    for t, ln in timed_lines:
        if t_ini is None and "[INICIO]" in ln and "MANIOBRA" in ln:
            t_ini = t
        m = SEAT.search(ln)
        if m and f"{m[1]}/{m[2]}" not in dmap:
            dmap[f"{m[1]}/{m[2]}"] = [t, m[3][0]]
        m = RV.search(ln)
        if m:
            rv[int(m[1])] = {"dur": float(m[2]), **{k: float(v) for k, v in re.findall(r"(\w+)=([\d.]+)s/", m[3])}}
    t_ini = t_ini or 0.0
    return {"dmap": {k: [round(t - t_ini, 2), c] for k, (t, c) in dmap.items()}, "rv": rv}


def real(tele, log):
    L = []
    for ln in open(tele, errors="ignore"):
        try:
            L.append(json.loads(ln))
        except ValueError:   # la última línea puede venir cortada
            pass
    S = [x["s"] for x in L[1:] if isinstance(x.get("s"), dict)]
    arm = [s for s in S if s.get("armed")]
    t0, laps, lap_t0, last_lap, tcmax, last = arm[0]["t"], [], arm[0]["t"], 0, 0, arm[0]
    for s in arm:
        tc = int(s.get("tc") or 0)
        tcmax, last = max(tcmax, tc), s
        if tc // 4 > last_lap and tc > 0:
            laps.append(round(s["t"] - lap_t0, 2)); lap_t0, last_lap = s["t"], tc // 4
    mp = [s["map"] for s in S if s.get("map")][-1]
    signs = ",".join(f"{a}/{b}:{c[0]}" for a, b, c in mp["confirmed"])
    lines = []
    for ln in open(log, errors="ignore"):
        a, _, b = ln.partition("\t")
        try:
            lines.append((float(a), b))
        except ValueError:
            pass
    ev = [(te, e) for x in L for te, e in x.get("ev", [])]   # DMAP del tele (log1114 trae otra corrida); RVSRC solo en el log
    rv = log_metrics(lines)["rv"] if any("[INICIO]" in b for _, b in lines) else {}
    crash = None if tcmax >= 12 else {"tc": tcmax, "t": round(last["t"] - t0, 1), "pose": (last.get("loc") or {}).get("pose")}
    return {"layout": f"{mp['direction']} {mp['parking']} {mp['park_w']:.0f} {signs}", "laps": laps, "crash": crash,
            "git": L[0].get("git"), "dmap": log_metrics(ev)["dmap"], "rv": rv}


def twin(d):
    t, lines = 0.0, []
    for ln in open(f"{d}/pi.log", errors="ignore"):
        if ln.startswith("[TWT] "):
            t = float(ln[6:])
        else:
            lines.append((t, ln))
    r = json.load(open(f"{d}/stop.json"))
    laps = (r.get("lap_times_s") or [])[:3]
    end = sum(laps) if len(laps) >= 3 else 1e9
    col = [c for c in (r.get("collisions") or []) + (r.get("ignored_contacts") or []) if c.get("t", 1e9) < end]
    crash = None
    if len(laps) < 3 or col or r.get("pass_side_violations"):
        c = col[0] if col else {}
        crash = {"why": "choque" if col else ("lado" if r.get("pass_side_violations") else str(r.get("stop_reason"))),
                 "t": c.get("t"), "obj": c.get("obstacle") or c.get("what") or c.get("kind"), "tc": r.get("tc_max")}
    return {"laps": [round(x, 2) for x in laps], "crash": crash, **log_metrics(lines)}


if __name__ == "__main__":
    out = real(sys.argv[2], sys.argv[3]) if sys.argv[1] == "real" else twin(sys.argv[2])
    print(json.dumps(out))
