# ============================================================
# Algoritmo genético (codificación real) sobre el GEMELO DIGITAL del carro — versión rápida (12-02)
# Minimiza el tiempo de las vueltas 1-3 en 3 acomodos que juntan las fallas que se repiten del gemelo,
# sin chocar ni pasar señales del lado equivocado. Al final valida base vs. mejor en los 11 acomodos.
# Correr: python -u ag_gemelo.py (clona la rama ag-colab en el commit fijo; necesita c++) Todo se configura en el bloque CONFIG.
# ============================================================
import os, sys, json, time, random, subprocess, shutil
from concurrent.futures import ThreadPoolExecutor

# ---------------- CONFIG ----------------
REPO_URL   = "https://github.com/Jessebnda/WRO_FE_2026_FoxRobotics.git"
BRANCH     = "ag-colab"
COMMIT     = "507bc5ae"          # versión fija del código (reproducible)
REPO_DIR   = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fox")   # clon fijo en COMMIT
# Los 11 acomodos que cubren el 90 % de las fallas que se repiten en el gemelo (barrido de 12 227 acomodos,
# piezas que fallaron 3 veces o más). Están en orden: cada uno suma lo que los anteriores no cubren.
# Formato: sentido, recta del cajón, posición del cajón (mm), asientos "recta/asiento:color".
ACOMODOS = [
    "CCW W 1567 N/X2:R,S/T1:G,S/T2:R,E/T1:G,E/T4:R,W/X1:G",       # 24 %
    "CCW W 1186 E/X2:G,N/T3:R,N/T4:G,W/T1:R,S/T1:G,S/T4:R",       # 38 %
    "CW E 1472 N/X2:G,S/T3:G,S/T4:R,W/T3:G,W/T4:R,E/X1:R",        # 52 %
    "CW N 1549 W/X2:R,E/T1:G,E/T2:R,N/T2:G,S/T1:G,S/T2:R",        # 61 %
    "CCW W 1399 S/X2:G,N/T1:G,N/T2:R,E/T1:R,E/T2:G,W/T1:R",       # 67 %
    "CCW S 1272 N/X2:R,W/T3:G,W/T4:R,S/T1:G,E/T3:G,E/T2:R",       # 72 %
    "CW E 1224 S/X2:G,N/T1:R,N/T2:G,E/X1:R,W/T3:G,W/T2:R",        # 77 %
    "CCW W 1322 N/X2:R,S/T3:G,S/T4:R,W/T1:G,E/T3:G,E/T2:R",       # 81 %
    "CCW S 1504 N/X2:G,W/T3:R,W/T4:G,S/X1:R,E/T1:G",              # 85 %
    "CCW S 1690 N/X2:R,S/T1:G,S/T2:R,W/T3:R,W/T2:G,E/T1:G,E/T4:G",  # 88 %
    "CW N 1136 W/X2:G,E/T1:R,E/T2:G,N/T1:R,N/T2:R,S/T3:R,S/T4:G", # 90 %
]
ENTRENA    = [0, 1, 2]           # el AG evalúa en estos 3 (52 %, los dos sentidos); VALIDA usa los 11
VALIDAR    = True                # al final: base vs. mejor en los 11 acomodos con el ruido 3
SEED       = 1                   # con el acomodo fijo, la seed solo mueve el arranque del sorteo interno
RUIDOS     = [1]                 # 1 ruido: la mitad de carreras; revisado con 6 ruidos no salió peor que con 2
POB        = 8                   # individuos por generación
GENS       = 20                  # 20 generaciones: revisado con 6 ruidos en los 11 acomodos, menos fallas que la base y −0.6 s
TIEMPO_MAX_MIN = 30              # corta al terminar la generación que pase de este tiempo
P_CRUZA, P_MUTA, SIGMA = 0.9, 0.10, 0.12   # prob. cruza, prob. de mutar cada gen (0.10: ver análisis de sensibilidad), sigma (fracción del rango)
TORNEO     = 2
WORKERS    = os.cpu_count() or 2    # en la Mac: 18 núcleos
RNG        = random.Random(2026)

# ---------------- GENES ----------------
# Solo perillas de DECISIÓN (cambian velocidad contra riesgo). No van las que MODELAN el carro:
# latencia Pi->motor, retardo del freno, K de PWM->mm/s: son medidas físicas; si se optimizan, el AG
# solo "aprende" a mentirle al modelo (latencia mínima = siempre gana) y en el carro real choca.
# (clave en config de la Pi, mínimo, máximo, entero, por qué ese rango)
GENES = [
    ("ROUTE_PROFILE_A_LAT_MM_S2",   2000, 2900, False, "acel. lateral en curva; agarre medido 2400 izq / 2750 der, >2900 derrapa"),
    ("ROUTE_PROFILE_A_BRAKE_MM_S2", 2000, 3500, False, "desaceleración planeada antes de curva/señal"),
    ("ROUTE_PROFILE_SIGN_MM",        150,  320, False, "a qué distancia de una señal empieza a bajar velocidad"),
    ("ROUTE_PROFILE_SIGN_NEAR_MM",   100,  250, False, "zona cercana a la señal (se fuerza <= SIGN - 20)"),
    ("ROUTE_BLIND_PWM",              110,  220, True,  "tope de velocidad en la vuelta 1 sin mapa"),
    ("ROUTE_PROFILE_MIN_PWM",        190,  255, True,  "piso de velocidad del perfil con mapa"),
    ("ROUTE_HARD_CLEAR_MM",           55,  100, False, "holgura mínima dura a señales (piso 55: deriva real de pose)"),
    ("ROUTE_W_CLEAR",                  4,   24, False, "peso holgura vs tiempo en la ruta de vuelta 1"),
    ("ROUTE_FULL_W_CLEAR",             1,    8, False, "peso holgura vs tiempo con el mapa completo (vueltas 2-3)"),
    ("ROUTE_CORNER_EXIT_CLEAR_MM",    50,  100, False, "reserva al salir de esquina (con 40 rozó en el real)"),
]
HOLGURA_SEÑAL_MM = 40     # por debajo de esto castiga (en el real la pose deriva ~4-8 cm)
CASTIGO_FALLA_S  = 60.0   # choque / lado equivocado / no completa 3 vueltas

# ---------------- PREPARAR REPO ----------------
if not os.path.isdir(REPO_DIR):
    subprocess.run(["git", "clone", "-q", "--depth", "1", "--branch", BRANCH, REPO_URL, REPO_DIR], check=True)
head = subprocess.run(["git", "-C", REPO_DIR, "rev-parse", "--short=8", "HEAD"], capture_output=True, text=True).stdout.strip()
assert head.startswith(COMMIT), f"el repo está en {head}, se esperaba {COMMIT}"
CAM = os.path.join(REPO_DIR, "src/RASPI/cam")
assert shutil.which("c++"), "falta compilador C++ (el firmware del ESP se compila para simularlo)"
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs"); os.makedirs(OUT, exist_ok=True)

# Base = carrera.json tal cual lo aplica la Pi (solo llaves que existen en config.py) + ajustes del banco.
sys.path.insert(0, CAM)
from pure_pursuit import config as C
_cj = json.load(open(os.path.join(CAM, "pure_pursuit/carrera.json")))
PI_BASE = {k: v for k, v in _cj.items() if not k.startswith("_") and hasattr(C, k)}
for g in GENES:
    PI_BASE.setdefault(g[0], getattr(C, g[0]))
PI_BASE.update({"ROUTE_MOTOR_CURVE_LIVE": False, "ROUTE_FINAL_AFTER_INSIDE": True, "ROUTE_FIX_FIT_MARGIN_MM": 25.0,
                "ROUTE_REPLAN_STALE_MAP": True,
                "SURPRISE_RULE": False})   # el modo sin cámara no simula sorpresas; los acomodos no traen ninguna
BASE = {g[0]: PI_BASE[g[0]] for g in GENES}   # individuo 0 = el carro de hoy

ENV = {**os.environ, "PYTHONPATH": ".", "PYTHONUTF8": "1", "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1",
       "MKL_NUM_THREADS": "1", "FOX_PARK_POS": "random", "TWIN_GEAR": "1.25",
       "TWIN_FW_PARAMS": "serial2_us_per_char=21.7,serial_us_per_char=10.85", "TWIN_PI_UART_US_PER_BYTE": "21.7",
       # gemelo calibrado con el carro real (mismo banco que usamos para aceptar cambios, 12-02)
       "TWIN_INO": "carrera", "TWIN_CAL_1202": "1", "TWIN_PARK_REAL": "1", "TWIN_TOF_ROI": "1", "TWIN_SLIP_REAL": "1",
       "TWIN_TAPE_ON_FLOOR": "1", "TWIN_REPLAY_CAL": "1", "TWIN_TOF_SHORT_K": "0.5", "TWIN_MOTOR_CURVA_REAL": "1",
       "TWIN_CAMERA_FROM_CALIB": "1", "TWIN_MOTOR_REAL": "1", "TWIN_VBAT": "11.5", "TWIN_LENS_CALIB": "pure_pursuit/lens_calib.npz",
       "TWIN_FW_OVER": json.dumps({"MOTOR_CURVE_LIVE": "false", "PARK_G_GEOM_CW_PLAN": "false"}),
       # costo de cómputo de la Pi 5 dentro del tiempo simulado, sorteado fijo -> la misma entrada da el mismo resultado
       "TWIN_COST_FIJO": "1", "TWIN_COST_FIRST": "1.95", "TWIN_COST_FRAME": "4.28", "TWIN_COST_DP": "5.8",
       # RECORTES (no cambian lo que se mide):
       "TWIN_STOP_TC": "12",     # corta al completar la esquina 12 = 3 vueltas: no simula el estacionado
       "TWIN_ORACULO": "1",      # sin cámara: la percepción sale de la geometría en vez de dibujar y procesar la imagen
       }

# ---------------- EVALUACIÓN ----------------
def reparar(ind):
    for (k, lo, hi, ent, _), i in zip(GENES, range(len(GENES))):
        v = min(hi, max(lo, ind[i]))
        ind[i] = round(v) if ent else round(v, 1)
    i_s, i_n = 2, 3
    ind[i_n] = min(ind[i_n], ind[i_s] - 20)
    return ind

def a_dict(ind):
    return {g[0]: (int(v) if g[3] else float(v)) for g, v in zip(GENES, ind)}

def correr(params, acomodo, ruido, tag):
    d = os.path.join(OUT, tag, f"n{ruido}")
    e = {**ENV, "TWIN_NOISE_SEED": str(ruido), "TWIN_LAYOUT": acomodo, "TWIN_PI_EXTRA": json.dumps({**PI_BASE, **params})}
    p = subprocess.run([sys.executable, "pure_pursuit/twin/tools/latencia/costo.py", str(SEED), d],
                       cwd=CAM, env=e, capture_output=True, text=True, stdin=subprocess.DEVNULL)
    shutil.rmtree(d, ignore_errors=True)     # el detalle de cada carrera pesa ~5 MB; solo se necesita la línea STOP
    for ln in p.stdout.splitlines():
        if ln.startswith("STOP "):
            return json.loads(ln[ln.index("{"):])
    raise RuntimeError(f"el gemelo no terminó:\n{p.stdout[-1500:]}\n{p.stderr[-1500:]}")

def calificar(r):
    """(segundos de vueltas 1-3 + castigos, ok, detalle). Lo que pase después de la vuelta 3 (parking) no cuenta."""
    v = (r.get("lap_times_s") or [])[:3]
    if len(v) < 3:
        return CASTIGO_FALLA_S, False, f"solo {len(v)} vueltas ({r.get('stop_reason')})"
    fin3 = sum(v)
    choques = [c for c in (r.get("collisions") or []) + (r.get("ignored_contacts") or []) if c.get("t", 1e9) < fin3]
    if choques:
        return CASTIGO_FALLA_S, False, f"choque t={choques[0]['t']:.1f}"
    if r.get("pass_side_violations"):
        return CASTIGO_FALLA_S, False, "señal del lado equivocado"
    h = r.get("min_clearance_sign_mm", 999)
    castigo = 0.05 * max(0.0, HOLGURA_SEÑAL_MM - h)
    return fin3 + castigo, True, f"vueltas {[round(x, 2) for x in v]} holgura {h:.0f} mm"

CACHE, N_EVAL, N_CARRERAS = {}, [0], [0]
def evaluar(inds, casos, ruidos):
    """{ind: [(aptitud, ok, detalle) por caso×ruido]} corriendo en paralelo todo lo que falte."""
    trabajos = [(ind, c, rz) for ind in inds for c in casos for rz in ruidos]
    def uno(t):
        ind, c, rz = t
        return t, calificar(correr(a_dict(ind), ACOMODOS[c], rz, f"e{abs(hash(t)) % 10**9}"))
    with ThreadPoolExecutor(WORKERS) as ex:
        res = dict(ex.map(uno, trabajos))
    N_CARRERAS[0] += len(trabajos)
    return {ind: [res[(ind, c, rz)] for c in casos for rz in ruidos] for ind in inds}

def aptitud_lote(pob):
    """Caché: un individuo repetido no se vuelve a simular."""
    nuevos = list(dict.fromkeys(tuple(i) for i in pob if tuple(i) not in CACHE))
    for ind, rs in evaluar(nuevos, ENTRENA, RUIDOS).items():
        CACHE[ind] = (sum(x[0] for x in rs) / len(rs), all(x[1] for x in rs), [x[2] for x in rs])
        N_EVAL[0] += 1
    return [CACHE[tuple(i)][0] for i in pob]

# ---------------- OPERADORES ----------------
def aleatorio():
    return reparar([RNG.uniform(lo, hi) for _, lo, hi, _, _ in GENES])

def torneo(pob, fit):
    return list(pob[min(RNG.sample(range(len(pob)), TORNEO), key=lambda i: fit[i])])

def cruza_blx(a, b, alfa=0.3):
    """BLX-alfa: cada gen del hijo sale del intervalo entre los padres, ampliado alfa por lado."""
    h1, h2 = [], []
    for x, y in zip(a, b):
        lo, hi = min(x, y), max(x, y); d = (hi - lo) * alfa
        h1.append(RNG.uniform(lo - d, hi + d)); h2.append(RNG.uniform(lo - d, hi + d))
    return h1, h2

def mutar(ind):
    return [v + RNG.gauss(0, SIGMA * (hi - lo)) if RNG.random() < P_MUTA else v
            for v, (_, lo, hi, _, _) in zip(ind, GENES)]

# ---------------- AG ----------------
t0 = time.time()
base = reparar([BASE[g[0]] for g in GENES])
print(f"Acomodos {ENTRENA} × ruidos {RUIDOS} = {len(ENTRENA)*len(RUIDOS)} carreras por individuo, {WORKERS} procesos.")
print("Evaluando la base (también compila el firmware)...")
aptitud_lote([base])
f_base, ok_base, det_base = CACHE[tuple(base)]
print(f"BASE  {f_base:.2f} s  ok={ok_base}  ({time.time()-t0:.0f} s)")

pob = [base] + [aleatorio() for _ in range(POB - 1)]
hist = []
for g in range(GENS):
    fit = aptitud_lote(pob)
    orden = sorted(range(len(pob)), key=lambda i: fit[i])
    mejor = pob[orden[0]]
    validos = [f for f in fit if f < CASTIGO_FALLA_S]
    hist.append((g, fit[orden[0]], sum(validos) / len(validos) if validos else None, len(validos)))
    print(f"gen {g}: mejor {fit[orden[0]]:.2f} s | sin falla {len(validos)}/{len(pob)} | "
          f"{N_EVAL[0]} individuos, {N_CARRERAS[0]} carreras, {(time.time()-t0)/60:.1f} min")
    if g == GENS - 1 or (time.time() - t0) / 60 > TIEMPO_MAX_MIN:
        break
    nueva = [list(mejor)]                                    # elitismo: el mejor pasa intacto
    while len(nueva) < POB:
        p1, p2 = torneo(pob, fit), torneo(pob, fit)
        h1, h2 = cruza_blx(p1, p2) if RNG.random() < P_CRUZA else (p1, p2)
        for h in (h1, h2):
            if len(nueva) < POB:
                nueva.append(reparar(mutar(h)))
    pob = nueva

# ---------------- RESULTADO ----------------
t_ag = time.time() - t0
f_best, ok_best, det_best = CACHE[tuple(mejor)]
print(f"\nBASE   {f_base:.2f} s  sin falla={ok_base}")
print(f"MEJOR  {f_best:.2f} s  sin falla={ok_best}")
print(f"Mejora {f_base - f_best:+.2f} s en {N_EVAL[0]} individuos ({N_CARRERAS[0]} carreras), {t_ag/60:.1f} min\n")
print(f"{'perilla':32s} {'base':>8s} {'mejor':>8s}  rango")
for (k, lo, hi, ent, why), vb, vm in zip(GENES, base, mejor):
    print(f"{k:32s} {vb:8g} {vm:8g}  [{lo}, {hi}]  {why}")
print("\nJSON para carrera.json:", json.dumps(a_dict(mejor)))

if VALIDAR:   # los 11 acomodos (90 % de las fallas que se repiten) con un ruido que el AG no vio
    t1 = time.time()
    v = evaluar([tuple(base), tuple(mejor)], range(len(ACOMODOS)), [3])
    print(f"\nVALIDACIÓN en {len(ACOMODOS)} acomodos, ruido 3 ({time.time()-t1:.0f} s):")
    for nombre, ind in (("base", tuple(base)), ("mejor", tuple(mejor))):
        ok = [x[0] for x in v[ind] if x[1]]
        print(f"  {nombre:6s} sin falla {len(ok)}/{len(ACOMODOS)}  promedio de los limpios {sum(ok)/max(1,len(ok)):.2f} s")
    print("  por acomodo (base | mejor):")
    for c, (a, b) in enumerate(zip(v[tuple(base)], v[tuple(mejor)])):
        print(f"   {c+1:2d}. {a[0]:6.2f} | {b[0]:6.2f}   {ACOMODOS[c].split()[0]}")

import matplotlib.pyplot as plt
gs = [h[0] for h in hist]
plt.plot(gs, [h[1] for h in hist], "o-", label="mejor")
plt.plot(gs, [h[2] for h in hist], "s--", label="promedio (sin falla)")
plt.axhline(f_base, color="gray", ls=":", label="base (carro de hoy)")
plt.xlabel("generación"); plt.ylabel("vueltas 1-3 [s], promedio de 3 acomodos")
plt.title("AG sobre el gemelo, 3 acomodos que juntan las fallas")
plt.legend(); plt.grid(alpha=.3); plt.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), "curva.png"), dpi=130)
print("Gráfica: curva.png junto al script")
