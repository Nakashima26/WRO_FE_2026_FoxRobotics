# paridad: gemelo CÁMARA con TWIN_LAYOUT = acomodo de cada corrida real. uso: run.py TAG runs(1109,1110..) modos(nom,cal) ruidos(1-6) [env extra JSON]
import os, sys, json, subprocess, shutil
from concurrent.futures import ThreadPoolExecutor
A = "/Users/jesse/fox-coord.noindex/auto_logs"
l1 = open(A + "/l1v.py").read(); exec(l1[l1.index("FW0 ="):l1.index("CANDS =")])
ENV.update({"TWIN_RELOJ_SIM": "1", "TWIN_ORACULO": "", "TWIN_BNO_LAT_S": "0.06", "TWIN_LOG_T": "1", "TWIN_STOP_TC": "12"})
CAL = {"TWIN_CAL_1202_SKIP": "steering.lag_tau_s", "TWIN_SERVO_TAU": "0.15"}
P = "/Users/jesse/fox-coord.noindex/paridad.noindex"
TAG, RUNS, MODES = sys.argv[1], sys.argv[2].split(","), sys.argv[3].split(",")
a, b = sys.argv[4].split("-"); RU = range(int(a), int(b) + 1)
EXTRA = json.loads(sys.argv[5]) if len(sys.argv) > 5 else {}


def wt(run):
    return "/Users/jesse/fox-coord.noindex/" + ("wt_paridad_b" if json.load(open(f"{P}/real/{run}.json"))["git"] == "bce1dca9" else "wt_paridad")


def pibase(w):
    cam = w + "/src/RASPI/cam"
    code = "import json;from pure_pursuit import config as C;cj=json.load(open('pure_pursuit/carrera.json'));print(json.dumps({k:v for k,v in cj.items() if not k.startswith('_') and hasattr(C,k)}))"
    d = json.loads(subprocess.run([sys.executable, "-c", code], cwd=cam, capture_output=True, text=True, env={**os.environ, "PYTHONPATH": "."}).stdout.strip().splitlines()[-1])
    d.update({"ROUTE_MOTOR_CURVE_LIVE": False, "ROUTE_FINAL_AFTER_INSIDE": True, "ROUTE_FIX_FIT_MARGIN_MM": 25.0, "ROUTE_REPLAN_STALE_MAP": True, "SURPRISE_RULE": True})
    return d


PB = {w: pibase(w) for w in {wt(r) for r in RUNS}}


def correr(job):
    run, mode, rz = job
    w = wt(run); cam = w + "/src/RASPI/cam"; d = f"{P}/{TAG}/{run}_{mode}_{rz}"
    if os.path.exists(d + "/stop.json"):
        return
    lay = json.load(open(f"{P}/real/{run}.json"))["layout"]
    e = {**ENV, **(CAL if mode == "cal" else {}), **EXTRA, "TWIN_NOISE_SEED": str(rz), "TWIN_LAYOUT": lay,
         "TWIN_PI_EXTRA": json.dumps({**PB[w], **({"DIGITAL_MAP_LOCK_TC": None} if run == "1119" else {})}), "TWIN_FW_OVER": json.dumps(FW0)}
    p = subprocess.run([sys.executable, "pure_pursuit/twin/tools/latencia/costo.py", "1", d], cwd=cam, env=e, capture_output=True, text=True, stdin=subprocess.DEVNULL)
    for ln in p.stdout.splitlines():
        if ln.startswith("STOP "):
            open(d + "/stop.json", "w").write(ln[ln.index("{"):])
            break
    else:
        os.makedirs(d, exist_ok=True); open(d + "/err.txt", "w").write((p.stdout + p.stderr)[-3000:])
    if rz != 1:
        try: os.remove(d + "/trace.csv")
        except OSError: pass


jobs = [(r, m, z) for z in RU for r in RUNS for m in MODES]
with ThreadPoolExecutor(int(os.environ.get("NPROC", "5"))) as ex:
    list(ex.map(correr, jobs))
print("fin", TAG, flush=True)
