"""
Parámetros de configuración del pipeline Pure Pursuit — WRO Future Engineers.

Hardware:
  Cámara  : Raspberry Pi Camera v2  (FOV ~62°, resolución proceso 640×480)
  Motor   : N20 DC 50:1 + etapa LEGO 2:1  → ratio total 100:1
  Servo   : SG90  (centro = 80°, límite mecánico ±35° efectivo en rueda)
  Chassis : 180×130 mm  |  batalla 113 mm
  ESP32   : recibe protocolo V2 por UART Serial2 (RX=17, TX=16) @ 115200
  Pi GPIO : LED en 27, botón arranque en 17

Ajusta primero CALIB_REAL_MM para que coincida con tu montaje de cámara,
luego corre calibrate.py para generar bev_calib.npz.
"""

import os
import numpy as np
from pathlib import Path

# ─── Frecuencia del pipeline ─────────────────────────────────────────────────
# Las ventanas de tiempo en FRAMES, los pasos por frame (slew, decay) y las EMA
# por frame se afinaron a ~14 fps (Pi 4). PI_FPS = fps reales del pipeline; con
# PI_FPS == FPS_NOMINAL fr()/per_frame()/ema_per_frame() devuelven el valor tal
# cual. Pi 5 (~28 fps): subir PI_FPS y las ventanas conservan su duración.
FPS_NOMINAL = 14.0
# Cámara a 60 fps (vision.open_camera); el ciclo no siempre procesa todos: con el HUD cada 6 cuadros
# los tiempos reales de 1032-1045 dan ~57 fps procesados. PI_FPS = fps reales del ciclo (el log imprime fps=...).
PI_FPS = float(os.environ.get("FOX_PI_FPS", "57"))


def fr(n):
    """Cuenta de frames afinada a FPS_NOMINAL -> misma duración a PI_FPS."""
    if n <= 0 or PI_FPS == FPS_NOMINAL:
        return n
    return max(1, int(round(n * PI_FPS / FPS_NOMINAL)))


def per_frame(x):
    """Paso por frame (grados/frame, conf/frame) -> mismo ritmo por segundo."""
    return x if PI_FPS == FPS_NOMINAL else x * FPS_NOMINAL / PI_FPS


def ema_per_frame(a):
    """Peso de EMA aplicado una vez por frame -> misma constante de tiempo."""
    if PI_FPS == FPS_NOMINAL or not 0.0 < a < 1.0:
        return a
    return 1.0 - (1.0 - a) ** (FPS_NOMINAL / PI_FPS)

# ─── Rutas ────────────────────────────────────────────────────────────────────
CALIB_FILE = Path(__file__).parent / "bev_calib.npz"
# Lente (calib_lente.py): K/dist/newK. vision.open_camera la aplica sola si existe.
LENS_CALIB_FILE = Path(__file__).parent / "lens_calib.npz"

# ─── BEV — imagen de salida ───────────────────────────────────────────────────
BEV_W      = 400          # píxeles de ancho
BEV_H      = 400          # píxeles de alto
MM_PER_PX  = 2.0          # escala: 1px = 2 mm  →  400px = 800 mm de cobertura

# Posición del robot en la imagen BEV (centro horizontal). Es el origen de
# CALIB_REAL_MM, que se mide desde el EJE DELANTERO: el eje trasero queda
# BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM más atrás, fuera de la imagen.
ROBOT_BEV_X = BEV_W // 2   # 200
ROBOT_BEV_Y = BEV_H - 20   # 380
# OJO: el comentario original decía "= batalla", pero la batalla es 113 mm
# (WHEELBASE_MM) y twin/camera.py pone el eje delantero a WHEELBASE_MM. Se
# deja 100 hasta medir; pendiente medir/decidir.
BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM = 100.0

# ─── GEOMETRÍA DEL VEHÍCULO — FUENTE ÚNICA ─────────────────────────────────────
# Todo lo que necesite medidas del carro las lee de aquí: track_map, digital_map,
# wro_field, map_view y el twin (twin/params.py). Va en config.py porque la Pi
# NO puede importar twin/ y el twin sí puede importar config.
# Marco: mm desde el EJE TRASERO; right + = derecha; fwd + = adelante;
# dir 0 = adelante, +90 = derecha, 180 = atrás, 270 (= -90) = izquierda.
# Fuente: GLB del CAD v2 (VehicleDirTest_V2.glb, SolidWorks, 2026-10-09), cajas
# alineadas al eje; el eje trasero es el origen. Atrás: borde de la llanta trasera
# (−21.8); adelante: cara del ultrasónico frontal (147.6; el chasis base acaba en 127.9).
ROBOT_LENGTH_MM      = 176.0    # medido 2026-10-22 en el carro (CAD decía 169.4); −21.8 … 154.2
ROBOT_WIDTH_MM       = 125.0    # medido 2026-10-22 en el carro (CAD decía 132)
WHEELBASE_MM         = 113.0    # CAD: 112.85 (el .ino también usa 113)
REAR_OVERHANG_MM     = 21.8     # CAD (borde de llanta trasera)
FRONT_OVERHANG_MM    = 41.2     # 176 − 113 − 21.8 (medido 2026-10-22; lo que sobra va adelante)
TRACK_MM             = 110.0    # CAD: entre centros de llantas traseras (±55; llanta de 22 mm)
WHEEL_DIAMETER_MM    = 43.0     # README (LEGO 4184286 / 6182551)
# Dirección v2 (README §2.4, piñón de 19 dientes, CAD): a tope de servo la rueda
# INTERIOR gira 53.1° y la EXTERIOR 37.0° (Ackermann ~106%). La dirección del carro
# (cremallera) mueve ambas ruedas; el modelo bicicleta del twin necesita UN ángulo
# equivalente: el que da el mismo radio al centro del eje trasero,
#   R = L/tan(δ_int) + T/2  (T = distancia entre pivotes, 60 mm)  →  δ_eq = atan(L/R).
# Con L=113: R ≈ 114.8 mm, δ_eq ≈ 44.5°. (El 46.32° anterior era del CAD viejo.)
KINGPIN_TRACK_MM         = 60.0   # README v2 §2.4 (SolidWorks)
WHEEL_INNER_FULL_LOCK_DEG = 53.1  # README v2 §2.4 (medido en el ensamble CAD)
WHEEL_OUTER_FULL_LOCK_DEG = 37.0  # README v2 §2.4
# Comando de servo (° desde el centro) con el que se logra ese tope: recorrido de la
# cremallera medido en el CAD (±71°, no el ±90° nominal).
# Medido 2026-10-22 en el tapete (twin/calib/medidas_20261022): R mínimo 123 mm der / 134 izq.
# Por si acaso se toma 134 a los DOS lados (usuario): atan(113/134) = 40.1°, que el ESP
# alcanza a ~73 ticks der (0.552°/tick) y ~68 izq (0.588°/tick); 70 = promedio para la Pi.
# Debe coincidir con RUEDA_TOPE_DEG de PurePursuit.ino y KAPPA_MAX de route_planner.py.
SERVO_FULL_LOCK_CMD_DEG   = 70.0
MAX_WHEEL_STEER_DEG  = 40.1   # bici a tope, R 134 mm (CAD decía 44.54 con la interior a 53.1°)
# OJO: MAX_STEER_DEG (pure pursuit) = 60 no coincide con esto; lo maneja otra tarea,
# no se cambia aquí.
# Cámara (NoIR ancho)
# Pose de la cámara del carro nuevo, sacada por PnP de bev_calib.npz (calibrada 2026-11-04 con
# 7 cruces en el piso; twin/calib/bev_marcas_carro_nuevo_20261104.png). Pinhole equivalente de
# 74° (error 3.2 px; el lente real tiene distorsión de barril). La inclinación sale 25-31° con
# cualquier FOV supuesto: el 45° de antes NO era el montaje real. Antes: 45° / 97 / 140 (supuestos).
# En el twin (ruta_perfil, 21 seeds) da 18/21 igual que la cámara vieja, 1.7 s más rápido.
CAMERA_TILT_DEG      = 25.47    # 2026-12-07 cámara remontada: lente recalibrado (40 fotos, f 489->468, centro +5/+8 px) + tablero 23 mm a 20/40 cm + bloques 0.7/1.0/1.5 m (centro y ±30 cm). Live: 100 a 900 mm -> 904 / alto 99; 150 a 800 der -> 780 / 142. Ojo: 0.8° de cabeceo (juego de una llanta) = -8 % en distancia Y alto. Antes: 22.78 / 72.6 / 133 (12-05)
CAMERA_HEIGHT_MM     = 75.1
CAMERA_FWD_MM        = 161.4
CAMERA_HFOV_DEG      = 83.0     # pinhole de la imagen ENDEREZADA (newK de lens_calib.npz, alpha 0.25: fx 365); el twin lo usa en CameraParams
CAMERA_RIGHT_MM      = 0.0      # supuesto: centrada
# Montajes de sensores: (right_mm, fwd_mm, dir_deg), en la CARA que mide (GLB del CAD v2).
# El CAD solo trae el ToF izquierdo (x −35.2…−27.7, fwd 100.6…120.6); el derecho se
# supone espejo. Los ToF laterales y el ultrasónico lateral quedan en fwd distinto.
SENSOR_MOUNTS = {
    "us_left":   (-63.5,  56.3, 270.0),
    "us_right":  ( 63.5,  56.3,  90.0),
    "us_front":  (  0.0, 147.6,   0.0),
    "tof_left":  (-35.2, 110.6, 270.0),
    "tof_right": ( 35.2, 110.6,  90.0),
    "tof_rear":  (  0.0, -19.6, 180.0),
    "tof_front": (  0.0, 141.4,   0.0),
}
# Carro v2 (2026-11-07): todavía SIN HC-SR04. El ESP llena dL/dR/dF del ACK con los
# ToF L/R/F pasados al montaje del sonar (FOX_US_DE_TOF en PurePursuit.ino), así que
# no son sensores aparte: el localizador y las lecturas de mapa los ignoran y usan
# tL/tR/tF. False = carro con sonares de verdad.
US_DESDE_TOF = True
# Alcance que el localizador acepta por ToF (mm). Antes fijo en 240 (VL53L0X del carro viejo): con
# US_DESDE_TOF el carro v2 va a 30-50 cm de las paredes y el EKF tiraba casi todas las lecturas ->
# la pose del ESP nunca se corregía y derivó ~20 cm en dos esquinas (corrida 2026-11-09, choque en
# la esquina SE yendo sobre la ruta). Laterales en Short ROI 16: error < 2 cm hasta 45 cm, -5 cm a 60,
# -19 cm a 80 (NOTAS_TOF 2026-10-21) -> 500. Frontal en Long, el firmware solo pasa status 0
# (cerca; status 2 lejos trae +20 cm de sesgo y sale -1) -> 500. Trasero roto/sin medir -> 240.
# 2026-11-09: la 13:02 no se rompió por el rango: el cajón medido está a w0≈1400 y esa corrida lo
# ubicó en 978 (42 cm mal), así que las paredes contradecían la pose. Con 240 las laterales (que en
# la recta leen 30-50 cm) casi nunca corrigen: en la 13:36 la pose iba ~20 cm corrida en la recta
# norte y el rojo N/X2 cayó a 19 cm de su asiento (no entró al mapa) y lo chocó. Laterales hasta
# 500 (Short ROI 16: <2 cm hasta 45, -5 a 60); frontal/trasero en 240 (Long: +20 cm más allá de 50).
# 2026-11-11 (corridas 35-42): el derecho real se queda en 460-500 desde ~45 cm (55 cm lee 463, 65 lee
# 484): ve el piso con el ROI de 16. Con 500 esas lecturas entraban y corrían la pose 10-25 cm hacia la
# derecha (roces en la sección 2). Izquierdo: 55 cm lee 526. Gemelo campo 36 con esa curva: 500/500
# termina 2/7, 480/450 termina 7/7.
# Distancia máxima entre el eco y un obstáculo conocido dentro del cono ToF.
# None conserva la asociación por el rayo central.
LOC_RACE_TOF_OCCLUSION_MM = None
# Diagnóstico (2026-11-23, orillas156: saltos laterales de ~9 cm en la recta 3): imprime [LOCUPD] cada corrección
# del EKF que mueve la pose >= estos mm (sensor, lectura, esperado, superficie). None = sin log.
LOC_LOG_UPD_MM = 15.0
# 2026-11-23 (orillas162): el ToF lateral ve las señales al pasar (20-120 mm donde la pared queda a 400-600) y en
# varias pasadas no cuadraba con la pose. Con esto, una señal confirmada por el mapa dentro del cono del ToF
# (a <= LOC_TOF_SIGN_MAX_MM) es referencia del EKF. None = apagado (el eco se descarta como antes).
LOC_TOF_SIGN_MAX_MM = 300.0
# 2026-11-23 (orillas165, verde W/T2 en la vuelta 3): en la esquina 7->8 el izquierdo leyó la isla 120 mm corto con
# 32° de incidencia y el EKF saltó la pose 100 mm (igual en orillas162: -123/103 mm). Con el cono ancho del VL53 la
# lectura oblicua sale corta: real - rayo central = -1/-4/-20/-71 mm a 0-20/20-30/30-40/40-60°. Antes 35° fijo.
LOC_TOF_MAX_INC_DEG = 30.0   # twin (ToF sin sesgo oblicuo): 35° 44/48, 30° 43/48, 25° 42/48. orillas166 (30°) limpia; orillas167 (27°) chocó S/X2R en vuelta 1 (pose 14 cm corrida tras la primera curva)
# 2026-11-25 (orillas243 + orillas252, choque en la vuelta 1 al salir de la esquina 2 hacia la recta N): con ~29°
# de incidencia el tL leyó la isla a 437 cuando se esperaban 580 (nu -148/-139) y el EKF movió la pose -120 mm en y.
# Con más de LOC_TOF_OBLIQUE_DEG de incidencia, una lectura más corta que lo esperado por más de
# LOC_TOF_OBLIQUE_MAX_NU_MM no se usa en pared/isla (el sesgo oblicuo es corto; las largas sí se usan).
# Sobre 235-253 rechaza 7 ecos (-98..-148), entre ellos los dos de los choques. None = apagado.
LOC_TOF_OBLIQUE_DEG = None
LOC_TOF_OBLIQUE_MAX_NU_MM = None
LOC_TOF_SIGN_HALF_DEG = 7.0    # medio cono del ToF (ROI 8); 13.5 era el de ROI 16. Ecos de bloque 162+164: ±7° -> mediana -0 mm, ±13.5° -> +4
LOC_TOF_SIGN_SIGMA_MM = 15.0   # + 2% de la lectura; la señal mide 50 mm y el cono 27°
# Opt-in (orillas247): en la esquina vuelta 1 el ToF lateral contra señal/bloque no debe girar la pose ni
# aceptar innovaciones grandes con un solo eco oblicuo. None = sin cambio.
LOC_SIGN_CORNER_TC_MAX = None       # tc del plan <= este valor cuenta como esquina temprana (típ. 2)
LOC_SIGN_CORNER_MAX_INNOV_MM = None # |nu| mayor se rechaza en esquina o giro rápido
LOC_SIGN_CORNER_NO_YAW = None       # True: K[2]=0 en esquina/giro (no corregir dh con un ToF lateral)
LOC_SIGN_CORNER_YAW_NU_MIN = None   # con NO_YAW: solo anula rumbo si |nu| supera este mm (None = siempre)
LOC_SIGN_CORNER_KEYS = None         # p. ej. ("tL",): gate solo en esos ToF; None = todos los sign/bloque
LOC_SIGN_TURN_YAW_DEG = None        # |Δyaw| por ACK que cuenta como giro (típ. 0.5–1°)
# orillas723/724 (12-01): en giro rápido el ToF lateral (pared/isla/bloque) leía 90-130 mm de más/menos y la
# corrección movía la pose 80-110 mm a media esquina -> el PP volteaba el volante a la pared. 725 (limpia): ninguna
# corrección > 47 mm en giro. Con |Δyaw| > LOC_TURN_YAW_DEG por ACK (10 Hz) se tiran las de |nu| > LOC_TURN_MAX_INNOV_MM.
LOC_TURN_YAW_DEG = 8.0
LOC_TURN_MAX_INNOV_MM = 60.0
LOC_TURN_RATE_DPS = None   # giro rápido por tasa (°/s, ventanas de 0.1 s) en vez de LOC_TURN_YAW_DEG por ACK (~60 ACK/s: 8°/ACK nunca pasaba)
LOC_TURN_COS_OK = 0.97          # pared/isla casi de frente: la corrección sí entra en giro (salida de esquina hacia el verde T1)
LOC_SIGN_MAX_INNOV_MM = 150.0   # eco de bloque: más que esto es otro objeto (724: z=42 esperado 262 -> pose +197)
LOC_TOF_MAX_MM = {"tL": 650.0, "tR": 450.0, "tF": 400.0, "tB": 240.0}  # tF 240->400 (orillas404: tF 341 a la pared W = pose 11 cm atrás, descartado; giró tarde y pegó en la 1a madera)
# orillas159 (tL 650): con la pared a >700 el izquierdo se satura y lee 600-645 (esperado 768/793/733 -> 645/622/607),
# salto falso de 121 mm. orillas160 (tL 600 y esperado <= 600): sin esos saltos pero la recta 3 (pared a 573-690)
# perdió el izquierdo y el golpe volvió (-88/-90). LOC_TOF_EXPECT_GATE: se descarta si lo esperado pasa de
# LOC_TOF_EXPECT_MAX_MM[key] (si no está, LOC_TOF_MAX_MM[key]).
LOC_TOF_EXPECT_GATE = True
LOC_TOF_EXPECT_MAX_MM = {"tL": 700.0}
LOC_EDGE_ALONG_MM = None  # opt-in: tL/tR en carrera solo corrigen si la misma cara sigue en el rayo con la pose ±este mm a lo largo (gemelo acomodo 8: tL junto a la punta de la isla leyó 360 vs 172 y movió la pose +184 mm)
# orillas673 (vuelta 3, S->W): la odometría se fue ~170 mm al este en la recta S y tF a la pared W (369 vs 567)
# se tiraba por LOC_TOF_MAX_MM["tF"]. Con valor (mm): en carrera (tc 3..11) se acepta tF hasta este rango solo si lo
# esperado es la pared exterior casi de frente (<=20°) y van 3 lecturas tF seguidas con innovación del mismo signo y
# dispersión <= LOC_REANCHOR_SPREAD_MM y |nu| <= 300; si el gate de 3σ la tiraría, reancla (abre P). None = apagado.
LOC_TF_WALL_MAX_MM = None
LOC_TF_WALL_NO_TURN = False   # True: el tF lejano a la pared no corrige con giro rápido (LOC_TURN_RATE_DPS); orillas825
# 2026-11-23 tL 480 -> 650: banco recta 3, real 620 mm lee 560-646 (media ~600, ±40). Con 480 el izquierdo no veía la
# pared exterior en rectas con señales a la derecha (N/T1-T4 verdes tapan el derecho) y la deriva llegaba entera a la
# recta 3 (orillas157: tR -84/-112 mm, golpe de volante). Más allá de LOC_TOF_FAR_FROM_MM la sigma crece por mm.
LOC_TOF_FAR_FROM_MM = 480.0
LOC_TOF_FAR_SIGMA_PER_MM = 0.15   # a 600 mm: 12 + 18 = 30 mm de sigma
# Corrección de pose para el visor durante maniobras, con el cajón ya fijado.
LOC_MANEUVER_VIEW = False
LOC_MANEUVER_MAX_INNOV_MM = 80.0
LOC_MANEUVER_WOOD_SIGMA_MM = 44.0  # incertidumbre de asociar el cono con la madera
LOC_MANEUVER_FRONT_OFFSET_MM = 32.0  # frontal Long en el rango cercano (calib. 2026-10-19)
# Ruido de proceso lineal del localizador (mm² por mm recorrido); None = el de antes. Ver localizer._predict.
LOC_ODOM_YAW_LAG_S = 0.0  # Retardo medido de IMU para predecir el desplazamiento en carrera.
LOC_ODOM_YAW_LAG_TC = (7, 8)  # tc donde aplica (deriva de ac5 v3); None = siempre
LOC_Q_XY_PER_MM = 2.0   # gemelo (s19/s7/s23, encoder 1.00 y 1.04): 2 -> 12+12+3 y 12+12+2 vueltas-esquina; sin esto con 1.04: 1+1+1
# Procedencia, para el twin (describe()) y para quien mida.
VEHICLE_DIMS_PROVENANCE = {
    "ROBOT_LENGTH_MM": "medido en el carro impreso 2026-10-22",
    "ROBOT_WIDTH_MM": "medido en el carro impreso 2026-10-22",
    "WHEELBASE_MM": "CAD v2 (GLB, 112.85)",
    "REAR_OVERHANG_MM": "CAD v2 (GLB)",
    "FRONT_OVERHANG_MM": "largo medido 2026-10-22 − batalla − voladizo trasero",
    "TRACK_MM": "CAD v2 (GLB)",
    "WHEEL_DIAMETER_MM": "README llanta 43 mm",
    "MAX_WHEEL_STEER_DEG": "medido 2026-10-22: R 134 mm (tope izq en tapete) a los dos lados",
    "CAMERA_TILT_DEG": "PnP de bev_calib.npz del carro nuevo (2026-11-21, 9 cruces)",
    "CAMERA_HEIGHT_MM": "PnP de bev_calib.npz del carro nuevo (2026-11-21, 9 cruces)",
    "CAMERA_FWD_MM": "PnP de bev_calib.npz del carro nuevo (2026-11-21, 9 cruces)",
    "SENSOR_MOUNTS": "CAD v2 (GLB); tof_right supuesto espejo del izquierdo",
    "BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM": "100 vs batalla 113, pendiente medir",
}

# ─── Puntos de calibración en el suelo (mm, relativo a eje delantero del robot) ──
# x_mm: lateral  (+ = derecha del robot)
# y_mm: distancia hacia adelante desde el eje delantero
#
# IMPORTANTE — por qué 9 puntos y no 4:
#   Una homografía con exactamente 4 puntos es un ajuste EXACTO: no hay forma
#   de detectar ni corregir un clic impreciso durante la calibración, y la
#   transformación se vuelve muy poco confiable fuera del área que cubren esos
#   4 puntos (extrapolación agresiva).  Con 9 puntos en grilla 3×3,
#   cv2.findHomography(..., RANSAC) puede promediar/filtrar el ruido de los
#   clics, y el área cubierta coincide con el rango real que usa
#   centerline.py (desde muy cerca del robot hasta ~550mm adelante).
#
#   Coloca marcadores físicos en el suelo en estas posiciones exactas y haz
#   clic en ellos EN ESTE MISMO ORDEN dentro de calibrate.py.
#
#          izquierda        centro         derecha
#   lejos:   P7 (-220,550)  P8 (0,550)   P9 (220,550)
#   media:   P4 (-150,300)  P5 (0,300)   P6 (150,300)
#   cerca:   P1  (-80, 80)  P2 (0, 80)   P3  (80, 80)
CALIB_REAL_MM = np.float32([
    [ -80.0,  80.0],   # P1: cerca-izquierda
    [   0.0,  80.0],   # P2: cerca-centro
    [  80.0,  80.0],   # P3: cerca-derecha
    [-150.0, 300.0],   # P4: media-izquierda
    [   0.0, 300.0],   # P5: media-centro
    [ 150.0, 300.0],   # P6: media-derecha
    [-220.0, 550.0],   # P7: lejos-izquierda
    [   0.0, 550.0],   # P8: lejos-centro
    [ 220.0, 550.0],   # P9: lejos-derecha
])

# Etiquetas legibles para cada punto (mismo orden que CALIB_REAL_MM)
CALIB_POINT_LABELS = [
    "P1 cerca-izq", "P2 cerca-centro", "P3 cerca-der",
    "P4 media-izq", "P5 media-centro", "P6 media-der",
    "P7 lejos-izq", "P8 lejos-centro", "P9 lejos-der",
]

# Umbral de error medio de reproyección (px BEV) a partir del cual calibrate.py
# advierte que probablemente un clic quedó mal puesto.
CALIB_MAX_MEAN_ERR_PX = 4.0

WALL_MARGIN_PX = 40

# ─── Color del piso (HSV) — tapete WRO: beige / madera cálida ────────────────
FLOOR_LOWER = np.array([0, 0, 140])
FLOOR_UPPER = np.array([35, 80, 255])

FLOOR_LOWER_BLUE = np.array([95, 50, 10])
FLOOR_UPPER_BLUE = np.array([150, 255, 220])

# ─── Corrección de color por el piso (otra iluminación) — ver color_corr.py ───
# Escala B,G,R de cada frame para que el piso de la franja de abajo quede del
# color que tenía en el cuarto de pruebas -> los rangos HSV de todo el proyecto
# siguen sirviendo con otra luz (orillas900: cinta naranja H 9->4, caía en rojo).
# Con la luz de siempre las ganancias salen ~1.00 (no cambia nada). Si en el
# cuarto de pruebas el log [COLOR] muestra ganancias lejos de 1, copia aquí el
# piso_BGR que imprime.
COLOR_CORR_ENABLED        = True
COLOR_CORR_FLOOR_REF_BGR  = (175.0, 198.0, 213.0)  # piso del cuarto de pruebas (medido en orillas854)
COLOR_CORR_EVERY_N        = 5      # re-mide el piso cada N frames (la tabla se aplica en TODOS)
COLOR_CORR_ALPHA          = 0.3    # EMA de la ganancia por medida (suave, no parpadea)
COLOR_CORR_ROI_TOP        = 0.70   # franja de medida: el 30% de abajo del frame (piso frente al carro)
COLOR_CORR_FLOOR_S_MAX    = 90     # px de piso: poco saturados...
COLOR_CORR_FLOOR_V_MIN    = 60     # ...y no oscuros (fuera paredes negras / sombras duras)
COLOR_CORR_MIN_FLOOR_FRAC = 0.5    # si menos de esto de la franja es piso (cono enfrente) -> no re-mide
COLOR_CORR_GAIN_MIN       = 0.6    # topes de ganancia por canal
COLOR_CORR_GAIN_MAX       = 1.8
COLOR_CORR_BRILLO_MAX     = 1.2    # el tono se corrige completo; el brillo sube máx. esto (más ->
                                   # conos rojos reales pasan el tope V<=160 del rango Red)
COLOR_CORR_SKIP_DELTA     = 0.02   # ganancias a menos de esto de 1.00 -> no aplica la tabla (0 ms)
COLOR_CORR_LOG_EVERY_S    = 2.0    # log [COLOR] en journalctl (0 = apagado)

FLOOR_LOWER_BLUE_WIDE = np.array([90, 15, 60])   # baja el mínimo de S y sube V
FLOOR_UPPER_BLUE_WIDE = np.array([150, 255, 230])

WALL_STRUCTURE_PX = 15   # <-- ajusta viendo tu imagen BEV real

FLOOR_LOWER_ORANGE = np.array([1,  70, 130])
FLOOR_UPPER_ORANGE = np.array([17, 160, 220])

# Lista usada por centerline.py — agrega más tuplas aquí si detectas más
# colores de piso que no quieres que bloqueen la ruta.
FLOOR_COLOR_RANGES = [
    (FLOOR_LOWER, FLOOR_UPPER),
    (FLOOR_LOWER_BLUE, FLOOR_UPPER_BLUE),
    (FLOOR_LOWER_ORANGE, FLOOR_UPPER_ORANGE),
]

# ─── Detección de centerline ──────────────────────────────────────────────────
CENTERLINE_ROW_STEP  = 15    # muestrear cada N filas
CENTERLINE_MIN_WIDTH = 20    # píxeles mínimos de espacio libre para aceptar fila
CENTERLINE_TOP_Y     = BEV_H // 3   # no subir más allá de 1/3 de la imagen
CENTERLINE_RAMP_PX   = 130   # horizonte de anticipo: empieza a abrir el path
                             # hacia el lado de paso a esta distancia Y de la lata.
                             # 2026-08-28: 200 -> 130 (con 200 el peso de las filas
                             # cerca del robot ya era ~0.5 con el cono lejos -> path
                             # se abría fuerte de lejos -> volantazo temprano).
                             # 2026-08-29: probé 180, EMPEORÓ (peso near-row 0.38
                             # -> 0.60 con el cono a 190mm -> obs saturaba) ->
                             # revertido a 130.
CENTERLINE_EXIT_RAMP_PX = 90   # 2026-08-28: sobre cuántos px de Y (pasada la
                              # lata) el peso de esquiva decae 1->0. Antes era
                              # OBS_INFLATE_R (~39px, ~2 filas) -> el path se
                              # enganchaba de golpe al centro apenas librado el
                              # círculo ("brinco hacia adentro"). 90px = arco de
                              # salida limpio, sin sesgar tanto tramo por delante
                              # que estorbe a la siguiente lata.

# ── Cap del steer de APROXIMACIÓN a un cono de color (2026-09-08) ────────────
# DESACTIVADO 2026-09-08. Idea original: un VERDE pide ~2x el desplazamiento de
# un ROJO -> la centerline saturaba el steer de lejos y el carro pivoteaba, así
# que se capaba |steer| a 26° mientras el cono estaba "lejos" (y_BEV < _Y) y se
# soltaba al cruzar _Y. En pista (orillas771, 1ra corrida con esto) el cap clavó
# el steer en exactamente -26.0°/obs -0.433 por ~1.5s en la esquiva del verde
# del segmento 4: no pudo cerrar el arco, se comió la pared de enfrente
# (dF 61->24) y se fue contra la exterior (dL 41->28) -> RECUPERANDO tarde con
# overshoot -> choque en el giro 4. La corrida anterior sin el cap (orillas770,
# commit 493af83) usó 27-37° libremente en 415 frames e hizo 12/12 limpio.
# El release por y_BEV >= 300 es estructuralmente tarde (a esa Y el cono ya te
# pasó de lado) y `_prev_steer_deg = steer_deg` clava el slew al valor capado.
# 0 = sin cap.
CENTERLINE_COLOR_APPROACH_MAX_STEER_DEG = 0.0
CENTERLINE_COLOR_APPROACH_Y            = 300.0   # px BEV; y del cono por debajo de esto = "lejos"
CENTERLINE_SMOOTH_WIN = 5    # ventana (impar) de media móvil sobre X post-muestreo
CENTERLINE_DEBUG      = False  # 2026-08-29: APAGADO. El log [CLDBG] fila-a-fila
                              # llenaba el journal de la Pi (74MB) y rotaba los
                              # datos útiles en minutos. Encender solo para
                              # depurar un brinco de path puntual.
CENTERLINE_COMMIT_W   = 0.12   # peso de esquiva a partir del cual el punto del
                              # path se FUERZA a la banda [ox+INFLATE_R,
                              # ox+off_max] del lado WRO correcto, pase lo que
                              # pase con la máscara de piso (siempre hay paso
                              # físico por ahí). Bajar = se compromete al lado
                              # antes; subir = deja que la máscara mande más
                              # tiempo.

# ─── Manejo de obstáculos en BEV ─────────────────────────────────────────────
# Tamaño físico real de los obstáculos (latas de refresco WRO ≈ 65 mm diámetro)
OBS_REAL_DIAMETER_MM = 80.0
OBS_PHYSICAL_R_PX    = round(OBS_REAL_DIAMETER_MM / 2.0 / MM_PER_PX)  # ≈ 16 px
OBS_SAFETY_R_PX      = 20    # margen de seguridad adicional (px)
OBS_INFLATE_R        = OBS_PHYSICAL_R_PX + OBS_SAFETY_R_PX             # ≈ 35 px

OBS_BIAS_SHIFT = 28    # desplazamiento lateral para sesgo de color WRO (px)

# Clamp del punto de paso de obstáculo (_pass_side_cx): el path pasa como
# máximo a OBS_INFLATE_R + esto del centro del cono. Evita que el trazador
# agarre el sliver de piso pegado a la pared (elige por ancho) y curle el
# path -> sobre-giro. ~30 px = medio carril de aire tras la inflación.
PASS_LANE_MARGIN_PX = 30
#  Rojo  → el robot debe pasar por la DERECHA → se infla más a la izquierda
#  Verde → el robot debe pasar por la IZQUIERDA → se infla más a la derecha

# ─── Escala única de urgencia por distancia (mm reales) ──────────────────────
# A esta distancia (o menos) del obstáculo: máxima agresividad de esquiva.
OBSTACLE_URGENT_MM = 180.0   # <= esto: reacción full (gain 1.0, lookahead corto)
# A esta distancia (o más): comportamiento normal/suave, sin urgencia.
# 2026-08-28: 350 -> 260. 2026-08-29: probé 450 (+ GAIN_MIN 0.15) para suavizar
# la reacción lejana; no ayudó al problema real (pivote por lookahead corto) y
# metía ruido -> revertido a 300 (compromiso, era 260).
OBSTACLE_CASUAL_MM = 300.0   # >= esto: reacción suave (gain STEER_DIST_GAIN_MIN)

# ─── Pure Pursuit ─────────────────────────────────────────────────────────────
LOOKAHEAD_PX   = 100.0    # distancia look-ahead en px BEV  (= 160 mm)
WHEELBASE_PX   = WHEELBASE_MM / MM_PER_PX   # batalla en px BEV (113 mm -> 56.5)
MAX_STEER_DEG  = 60.0    # límite mecánico del servo en grados
MIN_PATH_PTS   = 4       # puntos mínimos de path para considerar PP válido

# ── Límite de slew: cuánto puede cambiar el steer entre frames procesados ──
# En pista el steer saltaba +0.56 -> +0.20 -> +0.79 -> -0.28 (norm.) frame a
# frame = latigazo. Esto lo capa. 0 desactiva. 12°/frame @ ~15fps ≈ 180°/s,
# suficiente para esquivar sin dar el volantazo. En grados de steer (pre-norm).
# 2026-08-28: bajado 12->6 al pasar el pipeline de ~7fps a ~14fps (mismo °/s).
PP_STEER_SLEW_DEG = 6.0
# 0 = apagado. En recta sin lata cerca, tope de |steer| para no seguir el
# zigzag del path. Lo prende el preset del twin; el carro real queda en 0.
PP_OPEN_STEER_CAP_DEG = 0.0

# Lookahead variable — derivado de la escala de urgencia
# NOTA: 45 px saturaba el steer al tope mecánico (obs=±1.0) en cada esquiva
# con lata cerca -> el carro clavaba el volante, sobrepasaba y raspaba la lata
# al pasar (confirmado en pista, choque en rojo de inicio y en cada verde).
# 70 px conserva el "acortar para esquivar" sin pegar el límite.
LOOKAHEAD_MIN_PX      = 78.0   # 2026-08-28: 70->60 ("se sentía floja"). 2026-08-29: 60->78.
                              # orillas416: obs se iba a +0.85..+0.93 (casi tope) en cuanto
                              # veía el cono -> a ese lock y velocidad de crucero el carro
                              # NO traslada, PIVOTEA en el sitio (y del cono clavada, ~40mm/s
                              # vs ~300 crucero) -> la esquiva nunca "sale" como arco. 60px
                              # (120mm) hace que CUALQUIER offset lateral del path cerca del
                              # carro sature el steer (el propio comentario: "45px saturaba",
                              # "70px sin pegar el límite"). 78 lo baja a ~0.5 -> el carro
                              # sigue avanzando y esquiva en arco, no pivote.
LOOKAHEAD_MAX_PX      = 100.0
LOOKAHEAD_OBS_NEAR_PX = OBSTACLE_URGENT_MM / MM_PER_PX   # =90px  (180/2)
LOOKAHEAD_OBS_FAR_PX  = OBSTACLE_CASUAL_MM / MM_PER_PX   # =225px (450/2)

CENTERLINE_URGENCY_RELAX = 1.6

# ─── Urgencia frontal por pared (chasis apuntando DE FRENTE, no paralelo) ────
# DESACTIVADA por defecto: fuerza cx al lado despejado con peso 1.0 SIN rampa
# (steer duro instantáneo) y en rectas cerca de una esquina, con el piso del
# BEV parchado adelante, misfireaba. main no tiene esta lógica. Poner True para
# reactivarla.
FRONT_WALL_URGENCY_ENABLED = False
# Si hay pared/no-piso dentro de esta distancia MEDIDA A LO LARGO DEL EJE DEL
# CHASIS (columna ROBOT_BEV_X, no del hueco que el centerline elige), el
# chasis mismo está apuntando hacia ella -- distinto de "hay pared cerca a un
# lado", que es normal en un corredor angosto y no debe disparar esto.
# Empieza en 150mm, ajustar según comportamiento real en pista.
FRONT_WALL_CRITICAL_MM   = 150.0
FRONT_WALL_CRITICAL_PX   = FRONT_WALL_CRITICAL_MM / MM_PER_PX   # ≈75px
FRONT_CHECK_HALFWIDTH_PX = 30    # medio-ancho del "carril" frontal revisado,
                                   # en px BEV -- ajustar al ancho real del
                                   # chasis si hace falta más/menos margen

# Suaviza el steer de esquiva cuando el obstáculo aún no está crítico.
# Atenuación de steer por distancia — misma escala
STEER_DIST_GAIN_NEAR_PX = OBSTACLE_URGENT_MM / MM_PER_PX   # =90px  (180/2)
STEER_DIST_GAIN_FAR_PX  = OBSTACLE_CASUAL_MM / MM_PER_PX   # =225px (450/2)
STEER_DIST_GAIN_MIN     = 0.30  # 2026-08-28: 0.8 -> 0.45 -> 0.30. (2026-08-29 probé
                                  # 0.15 junto con OBSTACLE_CASUAL_MM=450; revertido,
                                  # el problema real era el lookahead corto.)
                                  # Reacción lejana suave; dentro de ~90px sube a 1.0.


# ─── Memoria de obstáculos (mapa rodante disperso) — obstacle_memory.py ───────
# El robot recuerda las latas vistas y las "arrastra" hacia sí mismo cuadro a
# cuadro usando avance asumido (velocidad) + giro del IMU (anguloGyro del ESP32),
# para no perder la inflación cuando la lata sale del campo de visión.
ROBOT_SPEED_MMS    = 350.0   # velocidad de marcha asumida (mm/s). Ajustar al carro real.
# A esta velocidad y ~7fps, el arrastre por frame ya es ~25px -- con el
# match radius en 50px (original), apenas 2 frames seguidos sin re-detección
# fresca (blur, oclusión momentánea) ya alcanzan a superarlo y _merge() crea
# un registro NUEVO en vez de actualizar el existente = objeto fantasma
# duplicado. Subido a ~3 frames de tolerancia -- NO más que eso, porque
# _merge() solo filtra por color, no por qué lado de una esquina está el
# objeto: dos obstáculos del mismo color pegados al interior en extremos
# opuestos de una esquina (fin de una recta / inicio de la siguiente) sí
# pueden quedar a esta distancia en BEV, y un radio más grande arriesgaría
# confundirlos entre sí en esa transición. Si el fantasma sigue apareciendo
# a este valor, el fix correcto ya no es este radio -- es hacer que
# _merge() respete la clasificación mine/beyond de OrangeLineTracker.
OBS_MEM_MATCH_PX   = 75.0    # radio para fusionar una detección nueva con una recordada (px BEV)
OBS_MEM_DECAY      = 0.06    # confianza perdida por frame sin re-ver el obstáculo (0..1)
                            # 2026-08-28: 0.12->0.06 al doblar fps (~7->~14), mismo decay/seg
OBS_MEM_MIN_CONF   = 0.4    # por debajo de esto el obstáculo recordado se descarta
OBS_MEM_REFRESH    = 1.0     # confianza al re-detectar (se satura en 1.0)

# ── Fade de la urgencia de esquiva SOLO para la centerline (2026-09-08) ──
# Una vez que el carro YA rodeó un cono por ÁNGULO y la cámara lo PERDIÓ, la
# MEMORIA del cono (no el cono) sigue acercándose por dead-reckon y la
# centerline sigue curvando alrededor -> volante de más aunque ya vas girado
# ("empujón" justo antes de PASADO, run 743: obs -0.35 -> -0.55 en yaw 45->54).
# Se baja a ~0 el `conf` que ve detect_centerline (wgt = ramp * conf, centerline
# .py) -> el fantasma deja de curvar el path y el carro rueda su propio arco.
# NO toca o.conf real: _prune / decay / trigger de RECUPERANDO siguen igual, así
# que ESTE fade NO puede disparar un RECUPERANDO falso.
# Doble candado: yaw alto (comprometido) Y conf < FADE_CONF (cámara lo perdió).
OBS_MEM_PATH_FADE_YAW_DEG  = 38.0   # yaw (deg) rodeado el cono para empezar a atenuar
                                    # su peso en la centerline. Subir si el carro
                                    # under-esquiva; bajar si aún sobre-gira / RECUPERANDO
                                    # entra tarde. 45->38 (2026-09-08): en el verde grande
                                    # RECUPERANDO entraba tan tarde que casi/rozaba la pared
                                    # -> el pivote-PASADO ahora dispara a yaw ~50 (era 57).
                                    # Sigue doble-candado con conf<0.9; esquivas normales
                                    # (yaw 20-25°, cono a la vista) no lo tocan.
OBS_MEM_PATH_FADE_SPAN_DEG = 12.0   # grados extra de yaw sobre los que el peso baja a 0
OBS_MEM_PATH_FADE_CONF     = 0.9    # SOLO atenúa si la conf ya cayó bajo esto (fantasma,
                                    # no un cono trackeado). Cono a la vista (conf~1) -> intacto.

# ── PASADO por PIVOTE (obstacle_memory._prune) ──
# DESACTIVADO 2026-09-08 (reporte del usuario, confirmado en orillas772).
# Idea: cuando el fade ya llevó el peso de un cono a 0 (yaw >= FADE_YAW+SPAN Y
# conf < FADE_CONF), declarar PASADO sin esperar a que la `y` dead-reckon cruce
# behind_y (que en pivote de cono CENTRADO llega ~15° tarde, run 743/744).
# PROBLEMA: dispara por YAW, no por posición del cono. En una esquiva dura el
# carro acumula 45-67° de giro con el cono TODAVÍA al lado del morro
# (orillas772: PASADO(pivote) yaw=67, cono en falta=+44px, x=144 pegado al
# morro) -> prune prematuro de memoria -> pasado=1 -> RECUPERANDO endereza
# ENCIMA del cono. El PASADO por posición (o.y > behind_y) + el trigger medido
# ya cubren el rebase real; el atraso de ~15° en pivote centrado es mal menor.
# Re-activar solo con un candado LATERAL (no disparar si el cono sigue dentro
# de ±ancho-de-carro y no está cerca de behind_y).
OBS_MEM_PIVOT_PASS_ENABLED = False
OBS_MEM_BEHIND_PAD = -35    # 2026-08-28: -18 -> -75 (rojo bien) pero -75 mató al
                            # verde: layout con verde a 40cm de la pared EXTERIOR
                            # -> traverse gigante -> a y=305 el verde sigue 150mm
                            # ADELANTE + al lado, RECUPERANDO enderezó el morro
                            # contra el verde. -35 (behind_y=345) es el punto medio:
                            # rojo un poco más tarde, verde no dispara prematuro.
                            # px: tirar el obstáculo (y disparar "pasado" ->
                              # RECUPERANDO en el ESP32) cuando bev_y > robot_y + pad.
                              # NEGATIVO a propósito: umbral en 380-18 = 362, o sea
                              # dispara cuando el CENTRO de la lata pasa ~18px por
                              # DELANTE del eje del robot (el morro ya la rebasó).
                              # En pista RECUPERANDO entraba tarde: con pad=12
                              # (umbral 392) la lata ya estaba "debajo" del carro y
                              # éste ya cruzado 45° -> el countersteer no alcanzaba
                              # a enderezar antes de la pared. -18 lo adelanta ~0.3s.
                              # Costo en esquiva ~nulo: a y=362 la lata ya casi no
                              # influye en las filas del path adelante (_ramp_weight
                              # ~0.14). OJO robot_y=380, BEV_H=400: no bajar de
                              # ~-19 sin revisar; el fallback y>=BEV_H de _prune()
                              # cubre el caso de que se salte el umbral por abajo.

# ── Arranque: rampa de velocidad asumida para el arrastre de la memoria ──
# _advance() acredita ROBOT_SPEED_MMS completos desde el frame 1, pero el carro
# sale de 0 y los primeros ~1s va más lento (y girando en el sitio). Eso marcha
# la lata recordada fuera de memoria antes de que el carro físicamente la
# rebase -> "pasado" falso en el rojo de inicio. Rampa lineal 0->1 sobre este
# tiempo (acumulado, NO se reinicia en cada giro).
OBS_MEM_LAUNCH_RAMP_S = 1.2

# ── Freno de ds_px por giro (obstacle_memory.update) ──
# En una esquiva de mucho ángulo el carro ROTA pero casi no avanza de frente.
# ds_px asume ROBOT_SPEED_MMS fijo -> sobre-marcha la lata hacia atrás ->
# PASADO/RECUPERANDO dispara con la lata todavía al lado (entra tarde por
# geometría). Se escala ds_px según |dheading| por frame:
#   |dheading| <= DEADZONE  -> factor 1.0 (recta / curva suave, sin cambio)
#   |dheading| >= FLOOR     -> factor SCALE_MIN (latiguazo)
#   entre medias            -> lineal
# Valores de pista (run5): recta ~1-3°/frame, latiguazo de esquiva ~11°/frame.
OBS_MEM_TURN_DEADZONE_DEG = 4.0
OBS_MEM_TURN_FLOOR_DEG    = 12.0
OBS_MEM_TURN_SCALE_MIN    = 0.3

# ── Freno de ds_px por ESQUIVA LATERAL (obstacle_memory.update) ──
# El freno por giro de arriba solo agarra esquivas ANGULARES (dheading grande).
# Una esquiva de DESPLAZAMIENTO LATERAL vira fuerte el servo para correrse de
# lado SIN rotar mucho el chasis -> dheading chico -> el freno por giro no la
# toca, pero el avance de frente igual cae (el servo torcido derrapa / la Pi
# baja la velocidad). Sin esto la lata esquivada se sobre-marcha, cruza
# behind_y todavía enfrente y se poda (run 2026-09-07: verde/rojo de arranque).
# Se escala ds_px por |steer_deg| con zona muerta ALTA: correcciones de recta
# (steer < DEADZONE, obs<~0.23) NO lo tocan; solo la esquiva real.
#   obs = steer_deg / 60  ->  DEADZONE 22°≈obs0.37,  FLOOR 50°≈obs0.83
# 2026-09-08 (tarde): 14/36/0.45 -> 22/50/0.72. A 14/36/0.45 este freno
# agarraba CUALQUIER esquiva (steer>14° = casi todas): el cono esquivado se
# quedaba "enfrente" en la memoria muchos frames -> prio/mem/obs seguían altos
# -> el carro sostenía el full-lock y no arqueaba, y el PASADO medido entraba
# tardísimo (RECUPERANDO a -50/-60°). Ahora solo un pivote de verdad
# (steer > ~22°) lo toca, y suave (0.72). El freno por |dheading| (OBS_MEM_TURN_*)
# y la rampa de arranque (OBS_MEM_LAUNCH_RAMP_S) siguen cubriendo los casos que
# este freno atendía.
OBS_MEM_STEER_DEADZONE_DEG = 22.0
OBS_MEM_STEER_FLOOR_DEG    = 50.0
OBS_MEM_STEER_SCALE_MIN    = 0.72

# ── Umbral de yaw del PASADO por PIVOTE (obstacle_memory._prune) ──
# Antes el trigger del pivote-pass usaba FADE_YAW + FADE_SPAN (38+12 = 50°) ->
# RECUPERANDO entraba recién con el chasis 50-62° cruzado (herr enorme, sobre-
# corrige y oscila). Desacoplado: el pivote-pass ahora dispara a este yaw, sin
# arrastrar el tuning del fade de centerline. La guarda `_piv_pending` (no
# enderezar si queda otro cono por esquivar) SIGUE usando el umbral alto (50).
OBS_MEM_PIVOT_PASS_YAW_DEG = 36.0   # 45 -> 36 (revert 2026-09-08). Subirlo a 45 para
                                   # matar un roce hizo que la centerline siguiera
                                   # clavando el volante 9° más de yaw -> latiguazos de
                                   # 60°+, y ahí el `ahead_tol` del trigger medido se
                                   # colapsa (tol=0 a |herr|>=58) -> PASADO(medido)
                                   # dispara tarde/errático (orillas772: 7 giros y a
                                   # rastras). 36 = config de orillas770 (12/12 limpio).
                                   # El roce real se arregla metiéndole chequeo LATERAL
                                   # al pivote-pass, no subiendo el yaw.

# ── Rebase LATERAL (obstacle_memory._prune) ──
# En una esquiva de ángulo el carro pasa la lata DE LADO, no de frente: el
# mapa rota con el heading y la lata cruza el eje del robot al lado opuesto
# de la esquiva. Ése es el momento de RECUPERANDO (enderezar y seguir), no
# cuando la lata cruza detrás en Y (que con mucho ángulo pasa ~1s después,
# con el carro ya sobregirado hacia la pared -- confirmado run5/run6).
OBS_MEM_LATERAL_MARGIN_PX  = 8.0    # px que la lata debe cruzar PASADO el eje (respaldo por x)
OBS_MEM_LATERAL_Y_BAND_PX  = 140.0  # solo cuenta si o.y > robot_y - esto
# Rebase lateral PRIMARIO: grados que el carro debe rotar (IMU) desde que vio
# la lata para contar que ya la rodeó -> PASADO/RECUPERANDO. Perilla de
# ganancia: más chico = RECUPERANDO se lanza más rápido (con menos giro).
# Bajado 35 -> 22: en pista disparaba a ~50° (a 8fps el heading salta ~12°/
# frame y se pasaba del umbral). 22 + la predicción (+|dheading|, ver
# _prune) lo lanzan ~20° antes.
# 2026-08-28: 29->33 fue un error — a ~14fps el lead d_pred (=|dheading/frame|,
# ~5° a 14fps vs ~12° a 8fps) es más chico, así que 33 quedaba por ARRIBA de lo
# que d_pred alcanza y lat-giro casi no disparaba: RECUPERANDO entraba por el
# respaldo lat-x a ~21° real y como el carro ya estaba regresando, salía por
# headingOk en 2-3 frames ("casi no dura"). Bajado a 22 -> lat-giro dispara
# PRIMERO a ~17° real (22 - 5 de lead), a mitad de esquiva, con error de heading
# todavía grande -> RECUPERANDO tiene trabajo que hacer y dura.
OBS_MEM_LAT_TURN_DEG       = 35

# ─── Trigger de "ya rodeé la lata de lado" -> PASADO/RECUPERANDO ──────────────
# obstacle_memory._lat_pass(), elegido por OBS_MEM_LAT_TURN_MODE:
#
#   "geom"  : GEOMÉTRICO por dead-reckoning del ancla (x0,y0 + giro + arco). Se
#             re-parchó 4 veces (angle, geom, geom v2, SPEED_SCALE 1.0/0.35/0.60)
#             y NUNCA funcionó en pista: el ancla integra IMU + modelo de
#             bicicleta + velocidad no medida y deriva 200-400mm en 1-2s ->
#             disparo prematuro (morro contra la lata) o tardío (57° de error).
#   "angle" : el carro giró >= OBS_MEM_LAT_TURN_DEG. Ignora dónde estaba la lata.
#   "off"   : sin rebase lateral en obstacle_memory; el rebase de ángulo lo
#             decide runtime_nuevo._measured_recup_trigger() por ESTADO MEDIDO
#             (el planner dejó de rodear la lata + chasis chueco), que NO integra
#             error. "PASADO y" de _prune (OBS_MEM_BEHIND_PAD) queda como
#             respaldo para el rebase DE FRENTE (la lata sale por abajo del BEV).
# 2026-08-29: "off". geom retirado como disparo (código sigue, dormido). El
# rebase lateral ahora es el trigger medido de runtime_nuevo (RECUP_MEAS_*).
# 2026-09-01 (rama SectionTurning): se probó "angle" y disparaba RECUPERANDO
# TEMPRANO (orillas445: con la lata aún 40-58px adelante) — lat-giro y lat-x
# disparan por el YAW de la esquiva, no porque la lata quedó atrás. De vuelta a
# "off" + trigger MEDIDO. Lo que sí se mantiene: supresión por naranja apagada
# (RECUP_SUPPRESS_NEAR_ORANGE_Y=9999). El giro falso cerca de la esquina se
# arregla en el ESP32 (trigger de giro nuevo), no matando el pasado en la Pi.
OBS_MEM_LAT_TURN_MODE      = "off"
OBS_MEM_LAT_TURN_ENABLED   = False  # compat (sin MODE: True->"angle")

# ─── Trigger de RECUPERANDO por ESTADO MEDIDO — runtime_nuevo._measured_recup_trigger ─
# Sustituto del ancla "geom". No hace dead-reckoning de la lata: mira el estado
# MEDIDO este frame y dispara RECUPERANDO cuando se cumplen las 3 cosas:
#   1) hubo una esquiva DE VERDAD en curso  (peso de rampa de detect_centerline
#      >= RECUP_MEAS_ARM_W en alguna fila junto al eje en algún frame),
#   2) el planner YA no rodea nada en las filas junto al eje (peso <=
#      RECUP_MEAS_CLEAR_W) por RECUP_MEAS_CLEAR_FRAMES frames seguidos,
#   3) el chasis quedó chueco respecto a la recta (|heading - heading_ref| >=
#      RECUP_MEAS_HEADING_DEG)  -> hay algo que enderezar.
# Separa solo con (3) el caso "esquiva suave con espacio" (heading chico -> PP +
# wall PID solos, NO dispara) del "latiguazo sin espacio" (heading grande ->
# dispara justo al terminar de rodearla).
RECUP_MEAS_ENABLED        = True   # rama SectionTurning: de vuelta a True. "angle" disparaba
                                   # RECUPERANDO temprano (orillas445). El medido espera a que
                                   # la lata quede atrás de verdad.
RECUP_MEAS_NEAR_PX        = 120.0  # px BEV por delante del eje: banda de filas cuyo peso
                                   # de esquiva se mira para ARMAR (hubo lata rodeada)
RECUP_MEAS_ARM_W          = 0.35   # peso de esquiva que ARMA el trigger
RECUP_MEAS_AHEAD_TOL_PX   = 60.0   # 2026-08-29: 30->90 (orillas412) -> 50 (orillas416).
                                   # La lata deja de "estorbar" cuando queda a <= esto
                                   # LONGITUDINALMENTE del eje (ry-oy). Con 90 el VERDE
                                   # disparaba measured a herr+45 con la lata aún 84px
                                   # adelante (su proyección BEV de cono alto la lee ~70px
                                   # más lejos de lo que está) -> RECUPERANDO metió el morro.
                                   # 50: la lata que se lee mal (verde) cae al respaldo
                                   # BEHIND_PAD, que solo dispara con y>345 (ya detrás de
                                   # verdad, y como la proyección la lee CORTA, la real está
                                   # aún más atrás -> seguro). El rojo, cuya y sí avanza,
                                   # sigue disparando measured ~10° antes que BEHIND_PAD.
# 2026-08-29 (orillas415): ahead_tol ENCOGE cuando el giro es grande. Un
# latiguazo grande barre un arco grande al enderezar; si la lata sigue adelante,
# RECUPERANDO le mete el morro (verde disparó a herr+59 con la lata 72px
# adelante -> choque). Rampa: tol pleno hasta HARD_LO grados, baja lineal a 0 en
# HARD_HI. El rojo de orillas415 (herr-47, funcionó bien) queda casi intacto
# (tol ~82); el verde (herr+59) sube su umbral a ~35 -> espera a que quede al
# lado antes de disparar.
RECUP_MEAS_AHEAD_TOL_HARD_LO = 32.0
RECUP_MEAS_AHEAD_TOL_HARD_HI = 58.0
RECUP_MEAS_CLEAR_W        = 0.05   # respaldo: peso junto al eje por debajo de esto = despejado
RECUP_MEAS_ARM_FRAMES     = 3      # 2026-08-29: la esquiva debe estar en curso tantos frames
                                   # seguidos (peso alto) antes de ARMAR. Un verde que se ve
                                   # 1 frame y se pierde (tras giro, FOV rasante) ya no arma
                                   # -> no entra a RECUPERANDO "super rápido" con la lata aún
                                   # enfrente (orillas417/418, reporte del usuario).
RECUP_MEAS_CLEAR_FRAMES   = 5      # frames seguidos "despejado" antes de poder disparar.
                                   # 3 -> 5 (2026-09-08, pedido del usuario): +~125ms @16fps
                                   # para pasar el cono con más holgura antes de enderezar.
                                   # Sube a 6 para +~185ms. Es el knob de "cuánto más dura
                                   # RECUPERANDO en mandarse" sin meter un delay directo.
RECUP_MEAS_CLEAR_FRAMES_CORNER = 1  # ...PERO si la línea naranja ya está encima
                                   # (near_y >= RECUP_SUPPRESS_NEAR_ORANGE_Y): disparar en
                                   # cuanto el path despeja 1 frame. El debounce de 3 dejaba
                                   # 2 frames con prio=0/mem=0/pasado=0 y el chasis chueco ->
                                   # el ESP32 metía un detectarEsquina() falso -> GIRANDO en
                                   # vez de RECUPERANDO (Verde6/Rojo2/CW, orillas440, ~2/3).
                                   # El pasado espurio (memory.last_passed) sigue suprimido
                                   # cerca de la esquina; esto solo adelanta el MEDIDO.
RECUP_MEAS_GENTLE_FRAMES  = 10     # despejado tantos frames CON heading siempre < HEADING_DEG
                                   # => fue esquiva suave, se desarma sin RECUPERANDO (~0.7s)
RECUP_MEAS_HEADING_DEG    = 25.0   # 2026-08-29 (15->25 tras orillas412): giro mín. vs la
                                   # recta para disparar. En pista una esquiva de verdad
                                   # llega a 35-64°; por debajo de 25 es deriva/esquiva
                                   # suave -> PP + wall PID solos.
# 2026-09-01: si la lata que "estorba" no se ve FRESCA (cámara: camR/camG=0)
# tantos frames seguidos -- con la esquiva armada y |herr| >= HEADING_DEG --
# se da el path por despejado aunque su ghost de memoria diga que sigue
# adelante. La lata salió del FOV durante el yaw grande -> el carro ya la
# rodeó; su dead-reckoning (~3px/frame) nunca vencía el ahead_tol que se
# achica con el yaw -> RECUPERANDO nunca disparaba y el ESP llegaba a la
# esquina ladeado 50° (orillas490).
RECUP_MEAS_GHOST_CLEAR_FRAMES = 3

# _merge/_dedupe de la memoria rodante: cuando la CÁMARA ve 2+ conos del mismo
# color en el mismo frame, son conos FÍSICOS distintos -- no dejar que la
# detección de uno "secuestre" el _Obs del otro. Con esto:
#   • _merge asigna 1:1 (una detección reclama a lo más un _Obs, y un _Obs es
#     reclamado por a lo más una detección por frame) -> la 2a detección crea
#     su propio _Obs en vez de re-anclar el del 1o.
#   • cada _Obs recuerda con qué otros _Obs fue CO-DETECTADO (codet_peers) y
#     _dedupe nunca fusiona ese par, aunque uno dead-reckone hacia el otro al
#     salir del FOV -- eso, no drift de velocidad, es lo que los acerca.
# Motivo (orillas ~2026-09-02): Verde6/Rojo1 en mi recta + Rojo5 en la recta
# siguiente, a ~20-40px en BEV (< OBS_MEM_MATCH_PX=75 y < OBS_MEM_DEDUPE_PX=85).
# La detección de Rojo5 caía dentro del radio del _Obs de Rojo1 y lo re-anclaba
# FRESCO cada frame -> el _Obs de Rojo1 nunca hacía dead-reckoning hacia atrás
# -> `blocking` del trigger medido de RECUPERANDO nunca se limpiaba -> el carro
# no entraba a RECUPERANDO hasta que Rojo5 salía del FOV (ya en la esquina).
# SIN Rojo5 el _Obs de Rojo1 sí dead-reckona y RECUPERANDO entra normal.
# False = comportamiento viejo (un solo _Obs para los dos conos).
OBS_MEM_SPLIT_CODETECTED = True

# Reaparición IMPOSIBLE (2026-09-15, ver ObstacleMemory._reaparicion_imposible).
# Una lata que la cámara no vio en el frame anterior no acepta una detección que,
# respecto a donde se detectó por última vez (rotada con el giro real del carro),
# aparece a la vez a más de LAT_PX de lado Y más de AHEAD_PX más adelante: es otra
# lata del mismo color. orillas954: el rojo de la recta siguiente se fusionaba con
# el rojo que se acababa de pasar (+66 lado, 25 adelante) y heredaba "mía".
# Replay de 16 runs: 4 rechazos, efecto solo en 954 y 933. False = comportamiento viejo.
OBS_MEM_REAPPEAR_REJECT   = True
OBS_MEM_REAPPEAR_LAT_PX   = 40.0
OBS_MEM_REAPPEAR_AHEAD_PX = 15.0

# Rotación del mapa de memoria con el signo FÍSICO (+dθ) en _advance (2026-09-15).
# El signo viejo (−dθ) predice la posición de un cono al frame siguiente PEOR que
# no rotar (18 runs: error lateral mediana 8.6 px vs 2.0 px con +dθ, 4.0 sin rotar).
# APAGADO a propósito: replay de 18 runs con True -> el PASADO sale ~1 frame antes
# en ~130 esquivas, PERO aparecen pasado=1 NUEVOS a media esquiva de OTRO cono que
# sigue enfrente (orillas931 x3, 936, 944 a +68° con el verde a 88 px): con el signo
# correcto el cono se sigue a través del giro, conserva su heading0 viejo y hereda
# yaw ajeno -> "PASADO esquiva", o su fantasma cruza behind_y antes -> RECUPERANDO
# con el otro cono enfrente (mismo modo de falla que orillas822). El signo viejo lo
# evitaba de rebote. No encender sin un candado que impida ese PASADO.
OBS_MEM_MAP_ROT_FISICA = False

# Frames que runtime repite pasado=1 al ESP32 (un mensaje serial perdido si no
# retrasaría/perdería RECUPERANDO). El ESP32 consume el pulso e ignora repeticiones.
PASADO_HOLD_FRAMES        = 6

# Suprimir pasado=1 (=> no RECUPERANDO) si la línea naranja está a near_y >= esto
# en el BEV (robot en y=380, así que 285 = línea a <=~190mm = esquina inminente).
# En RECUPERANDO el ESP32 no evalúa detectarEsquina() -> un pasado justo antes de
# la esquina metía el giro ~0.5s tarde y el carro se llevaba el cono de la recta
# siguiente (orillas420/421). El giro mismo endereza el heading.
# 2026-09-01 (rama SectionTurning): NEUTRALIZADO (9999) — esta supresión era la
# causa del "GIRANDO en vez de RECUPERANDO cerca de la naranja". Con la maniobra
# por-tramos la esquina la maneja APROXIMANDO (no pasado->RECUPERANDO), así que
# ya no hace falta suprimir. Volver a 285 si se retoma el giro continuo.
RECUP_SUPPRESS_NEAR_ORANGE_Y = 9999.0

# ...PERO NO suprimir si el pasado vino del trigger MEDIDO (esquiva de ÁNGULO
# real — cono rojo/verde en la MISMA recta, cerca de la esquina). Ahí el chasis
# quedó chueco y RECUPERANDO SÍ hace falta: sin él, el carro ladeado dispara un
# FALSO detectarEsquina() (ultrasónico lateral lee "sin pared" por el yaw) y
# gira ~90° encima del ladeo (reporte del usuario 2026-08-31: "esquiva rojo en
# la recta, tenía que entrar recuperando, en cambio entró a girando"). La
# supresión sigue matando el pasado ESPURIO (memory.last_passed / BEHIND_PAD
# head-on, sin esquiva de ángulo), que era el caso de orillas420/421.
# False = supresión ciega de siempre (revertir si esto retrasa el giro y se
# lleva el cono de la recta siguiente).
RECUP_SUPPRESS_KEEP_MEASURED = True

# Tras un rebase MEDIDO cerca de una esquina (RECUP_SUPPRESS_KEEP_MEASURED):
# una vez que RECUPERANDO terminó de enderezar, forzar prio=1 (giro bloqueado)
# estos frames más antes de soltar el giro. Sin esto el ESP32 disparaba
# detectarEsquina() ~0.5s ANTES del punto real (reporte del usuario,
# orillas429: "el giro se activó mucho antes, le faltó medio segundo").
# ~3 frames @ ~15fps ~= 0.2s. Subir si el giro sigue entrando temprano.
RECUP_CORNER_TURN_DELAY_FRAMES = 3

# est=G debounce: frames CONSECUTIVOS de est=G en el ACK del ESP32 antes de dar
# el giro por real y borrar/apagar la memoria de obstáculos. Un est=G espurio
# (ACK con ruido, "est=G fantasma tras verde") ya NO dispara el wipe de memoria
# a media esquiva -> RECUPERANDO deja de perder la lata que venía siguiendo.
TURN_EST_G_CONFIRM_FRAMES = 2

# ─── Detector de obstáculos DURANTE el giro (mid_turn.py) ────────────────────
# FASE 1: solo observa y registra (línea [MTURN] en journalctl). NO cambia el
# steering ni manda nada al ESP32. Sirve para medir en pista si la detección
# mid-turn confirma latas reales sin fantasmas, antes de cablearla al firmware.
# La memoria rodante sigue apagada durante el giro; esto es aparte.
MIDTURN_WINDOW            = 4      # frames de historia (ring buffer)
MIDTURN_CONFIRM_FRAMES    = 3      # de esos, cuántos deben coincidir en color+posición
MIDTURN_ROI_MAX_MM        = 280.0  # distancia real máx. robot->lata para contarla
MIDTURN_ROI_HALF_ANGLE_DEG = 45.0 # semiapertura del cono "hacia adelante" del ROI
MIDTURN_POS_TOL_PX        = 50.0   # tolerancia de posición BEV entre frames (100 mm)
MIDTURN_MIN_GYRO_DEG      = 25.0   # no mirar antes de este avance de giro (los
                                   # primeros grados ven la esquina / la recta que
                                   # se deja atrás, no la recta nueva)
MIDTURN_SIDE_DEADBAND_PX  = 24.0   # |bev_x - eje| bajo esto -> lado '?' (indeciso)

# ── MODO "geom" — cómo funciona ─────────────────────────────────────────────
# Al detectar la lata se guarda su posición (x0,y0) y el heading del IMU.
# Cada frame se reproyecta esa posición al marco ACTUAL del robot aplicando el
# ego-movimiento: rotación = Δheading REAL del IMU (exacto), avance = longitud
# de arco s = R·Δθ con R = WHEELBASE/tan(steer) del modelo de bicicleta (usa el
# steer que de verdad se comandó, NO una velocidad adivinada). El ancla o.xr/
# o.yr en obstacle_memory hace justo esa integración.
#
# La lata está "rodeada" cuando, en el marco actual, queda:
#     |X_r| >= CLEAR_PX      (fuera del pasillo recto del robot, a cualquier lado)
#   Ó  Y_r  <= AHEAD_MARGIN  (ya al costado / detrás del eje)
#
# ── Constantes DERIVADAS (no ajustar salvo que cambie el hardware) ──────────
# CLEAR_PX = medio ancho del chasis + inflado de la lata. Si el centro de la
# lata está a >= esto del eje de avance, el borde del carro libra el borde
# inflado de la lata yendo recto.
ROBOT_HALF_WIDTH_PX      = round(ROBOT_WIDTH_MM / 2.0 / MM_PER_PX)  # carro 125 mm
OBS_MEM_GEOM_CLEAR_PX    = ROBOT_HALF_WIDTH_PX + OBS_INFLATE_R   # 35 + 36 = 71 px
# ── Perillas de AJUSTE FINO (mover solo estas en pista) ─────────────────────
# AHEAD_MARGIN_PX: cuánto puede seguir ADELANTE la lata (marco actual) y aún
# contar como rebasada. 0 = exactamente al través. +N = adelanto (latencia
# serial). NEGATIVO = exige que quede N px DETRÁS del eje trasero -> más margen.
# Subir -> RECUPERANDO más PRONTO.  Bajar/negativo -> más TARDE.
OBS_MEM_GEOM_AHEAD_MARGIN_PX = 0.0
# MIN_DTHETA_DEG: giro real mínimo del IMU antes de que "geom" pueda disparar.
# Garantiza que hubo una esquiva de verdad (una esquiva rota >=20-30°; el ruido
# en recta <8°). Subir si dispara en falso en tramos rectos.
OBS_MEM_GEOM_MIN_DTHETA_DEG   = 12.0
# SPEED_SCALE: multiplicador final del avance del ancla (escape hatch). Si en
# pista RECUPERANDO entra sistemáticamente TARDE -> subir (1.1-1.3); si entra
# PRONTO -> bajar. Dejar en 1.0 salvo evidencia.
OBS_MEM_GEOM_SPEED_SCALE      = 0.60  # 2026-08-28: 1.0 -> 0.35. En el pivote del
                                      # verde (steer suave, yaw ~2°/frame, casi
                                      # sin traslación) el modelo de bicicleta
                                      # sobre-marcha el ancla ~3x -> geom disparaba
                                      # PASADO con el verde aún 130mm al frente.
                                      # 0.35 alinea el avance del ancla con el
                                      # avance real medido (detección y).
# El ancla geom (x0,y0,heading0) NO se fija hasta que la lata se detecta a
# `y >= esto` en el BEV. Más arriba (horizonte) la proyección cámara->BEV es
# basura -> el dead-reckoning arrancaba de un punto inventado (visto en pista:
# ancla Xr=-124 Yr=+212 con la lata enfrente -> RECUPERANDO -> choque).
OBS_MEM_ANCHOR_MIN_Y          = 200.0

# Anti "pasado" espurio: para disparar RECUPERANDO, la lata debió estar de
# verdad adelante en algún frame (y_min de DETECCIÓN < robot_y - esto). Una
# detección que nace proyectada con y grande (borde inferior del BEV, lata muy
# cerca al arrancar) NO cuenta como rebase -> se descarta callada.
OBS_MEM_PASSED_MIN_AHEAD_PX = 40.0
                                      # (la lata sigue a la altura del carro,
                                      # no muy adelante todavía)

OBS_MEM_MAX        = 12      # tope de obstáculos recordados (seguridad)
OBS_MEM_BEHIND_X_HALFWIDTH = 90.0   # px: al salir la lata por el borde inferior
                                      # del BEV, se cuenta como "pasada" solo si
                                      # |x - robot_x| < esto (rebase real, no
                                      # ruido de rotación que la saca de lado)
# 2026-09-01: la poda por "y > behind_y" solo dispara PASADO (=> RECUPERANDO) si
# la lata está a |x - robot_x| <= esto al cruzar. Un rebase DE FRENTE deja la
# lata bajo la nariz; una lata muy de lado que cruza por dead-reckoning es un
# cono del SIGUIENTE segmento mal proyectado, y su falso PASADO le roba el
# trigger de RECUPERANDO a la esquiva en curso (orillas487: 2do rojo a ~66px).
OBS_MEM_PASSED_X_HALFWIDTH = 50.0
# 2026-09-02: ...PERO x0 centrado NO es la única vía. Si el carro GIRÓ (IMU)
# >= esto grados desde que vio la lata, fue una esquiva de ÁNGULO real y la
# rodeó de verdad -> PASADO aunque su x0 quede de lado (verde slot 2, x0=144:
# 56px de lado, pero el chasis giró ~50° -> hay que enderezar = RECUPERANDO).
# Un cono del SIGUIENTE segmento NO acumula ese giro (aparece a media/final de
# la esquiva) y además clasifica beyond -> ese SÍ se queda en DESCARTE_DE_LADO.
# Antes (ee27dd1) el verde esquivado caía en DESCARTE y nunca mandaba
# RECUPERANDO -> el ESP llegaba a la esquina ladeado y hacía la MANIOBRA a ~50°.
# 30 > RECUP_MEAS_HEADING_DEG(25): "giro grande" inequívoco, no una esquiva
# suave que PP endereza solo.
OBS_MEM_PASSED_YAW_DEG = 30.0
# 2026-09-10: ...y la suposición de arriba ("un cono del siguiente segmento NO
# acumula ese giro y además clasifica beyond") falló en orillas822 vuelta 2: un
# verde secundario apareció a ~yaw -22 en plena esquiva del ROJO, acumuló 39° del
# giro del rojo, y sin naranja a la vista nunca se clasificó beyond (el LOCK lo
# saca de la esquiva pero no marca el objeto) -> "PASADO y=358 x0=147 yaw=39
# esquiva" con el rojo todavía 80px enfrente -> RECUPERANDO -> choque.
# True = la vía por giro solo cuenta para una lata que fue OBJETIVO de la esquiva
# en algún frame (primaria del LOCK o única en mi recta, _Obs.was_target).
OBS_MEM_PASS_REQUIRE_TARGET = True
# 2026-09-04: "centrado" (x0 dentro de PASSED_X_HALFWIDTH) por sí solo NO basta
# -- un obstáculo puede aparecer centrado a distancia y aun así requerir una
# esquiva fuerte en curso cuando el carro ya está cerca (steer grande). Ese caso
# es del trigger MEDIDO (yaw real), no de este respaldo "de frente", que fue
# pensado para el obstáculo que de verdad no necesita esquivarse. Exige que el
# steer ACTUAL esté por debajo de esto para contar como "centrado" -- si hay
# esquiva en curso, este respaldo se queda callado y deja pasar el rebase al
# trigger medido.
OBS_MEM_PASSED_FRONT_STEER_MAX_DEG = 12.0

# 2026-09-01: LOCK al obstáculo primario (runtime_nuevo). Con >=2 conos se fija
# uno (bbox de cámara más grande = más cerca; después por posición) y el resto
# NO entra a la centerline hasta pasarlo. Un cono a <= esto px del lock cuenta
# como el mismo. Evita el zigzag de dos lados de paso opuestos (orillas488).
LOCK_MATCH_RADIUS_PX = 70.0
# 2026-09-10: el LOCK sigue al cono fijado por posición, pero cambia a otro que
# esté >= LOCK_SWITCH_CLOSER_PX más cerca (en y BEV), VISIBLE este frame (una
# detección a <= LOCK_SWITCH_VIS_PX) y todavía enfrente (y <= LOCK_SWITCH_MAX_Y).
# orillas828 vueltas 1-2: LOCK en un verde lejano (y=124-150) mientras el rojo
# reaparecía a y=280-284 -> rojo sin esquivar. 60 >> los 12px de orillas488 (el
# caso de vaivén que el LOCK evita). MAX_Y=320 deja fuera un cono que ya va al
# lado del carro (esos se ven a y~330-345 y solo estimados, no visibles).
# 2026-09-14: 60 -> 40. orillas932 v1: el verde de la recta siguiente se vio 1 frame
# antes que el rojo (entraba por el borde de la imagen durante RECUPERANDO), el LOCK
# quedó en el verde y el rojo apareció 52/49/48px más cerca -> nunca cambió -> choque.
# 40 sigue >> 12px de 488. Se probó "re-elegir por bbox al llegar el 2do cono" en vez
# de esto y en orillas936 eligió un verde FANTASMA de memoria (sin detección, tomaba
# prestado el bbox del rojo) -> choque; esta regla exige VISIBLE, un fantasma no pasa.
# Simulado en 928-936: solo cambia el frame del choque de 932 (+2 cambios verde->verde
# al arrancar).
LOCK_SWITCH_CLOSER_PX = 40.0
LOCK_SWITCH_VIS_PX    = 25.0
LOCK_SWITCH_MAX_Y     = 320.0
OBS_MEM_DEDUPE_PX  = 85.0    # 2026-08-29: 55 -> 85. Un cono cerca de la cámara se
                              # re-proyecta saltando >55px frame a frame -> _merge
                              # creaba 2 registros que _dedupe no fusionaba -> nobs=2
                              # fantasma, steer oscilando (lap 3 orillas420). Los
                              # obstáculos WRO reales están a >=200mm (>=100px BEV) así
                              # que 85 no confunde dos latas de verdad.

# Red de seguridad para runtime_nuevo.py: si el ESP32 se queda atorado
# reportando est=G (ack perdido, giro real que nunca termina, etc.), no
# dejar la memoria de obstáculos apagada para siempre — un giro real dura
# bastante menos que esto.
TURN_TIMEOUT_S = 3.0

# ─── Hint direccional (obstáculo lejano, fuera de rango BEV) ─────────────────
# Un objeto rojo/verde detectado en la imagen de cámara CRUDA (no en BEV) que
# todavía no proyecta dentro del rango calibrado.  Se usa SOLO para empezar a
# centrar el steer con anticipación.
# Lata que la cámara sigue viendo pero cuyo pie cae fuera de los 400 px.
# No entra a la memoria ni al filtro de la naranja: solo abre la línea hacia
# el lado de paso mientras el bbox siga ahí. El horizonte (>2.2 m o >1.4 m
# de lado) no cuenta.
FAR_LINE_SHIFT_PX    = 56      # tope del desplazamiento, = inflado de la lata
FAR_LINE_RAMP_PX     = 250.0   # abre la línea arriba; no llega al lookahead (20 cm)
FAR_LINE_MIN_FWD_MM  = 200.0
FAR_LINE_MAX_FWD_MM  = 2200.0
FAR_LINE_MAX_LAT_MM  = 1400.0

# Mapa digital: asientos vacíos, cajón conocido, altura por sonar frontal
# y ToF trasero. La cámara solo vota el asiento. El volante lo usa si
# DIGITAL_MAP_STEER está prendido.
DIGITAL_MAP_STEER = False
# Ruta de una vuelta calculada UNA vez con route_planner (mínimo tiempo con
# curvatura, pilares por color, paredes) en vez de rearmar _build_line en cada
# frame. Solo tiene efecto con el mapa digital (y DIGITAL_MAP_STEER para que
# mande el volante). Apagado: comportamiento idéntico al anterior.
ROUTE_PLANNER = False
# Backend de ROUTE_PLANNER: "qp" = route_planner.plan_lap (default),
# "joint" = racing_line_astar.plan_lap_joint (DP en el anillo).
RACING_LINE = "qp"
# Esquina open/closed/island con mapa conocido (corner_planner). On también
# si DIGITAL_MAP_SEED_CONFIRMED (freeze twin). Rojo → closed/island, nunca open.
CORNER_PLANNER = False
# Twin / pruebas: sembrar DigitalMap.confirmed con todas las latas del Field
# al armar (mapa ya conocido = vueltas 2–3). El carro real no lo usa.
DIGITAL_MAP_SEED_CONFIRMED = False
# Twin: al llegar a este tc, sembrar confirmed desde el Field, congelar votos
# y (si ROUTE_PLANNER) forzar replan. 0 = off. Típico 4 = tras 1ª vuelta.
DIGITAL_MAP_FREEZE_AT_TC = 0
# Desde este conteo de giros las señales confirmadas no cambian de asiento; None = como antes.
DIGITAL_MAP_FREEZE_TC = None
# Recta del cajón = marco del mapa (convención, no dato del campo: el tapete es
# simétrico a 90°). El carro real no tiene de dónde leerla y no la necesita.
DIGITAL_MAP_PARKING = "W"
# Sentido de carrera del mapa. None = lo decide el ESP (dir= del ACK, fijado
# una vez; runtime_nuevo._update_digital). "CW"/"CCW" lo fuerza desde el
# arranque (solo pruebas; el twin inyecta la verdad salvo DIGITAL_MAP_INJECT_TRUTH=0).
# Ojo: CORNER_TURN_DIR_OVERRIDE manda sobre el dir= del ESP.
DIGITAL_MAP_DIRECTION = None
# Con DIGITAL_MAP_STEER: aguanta el giro rápido (prio=1) hasta que el sonar
# frontal lea esto (cm), para que el arco salga al centro del carril de la
# recta siguiente y no pegado a la isla. No aplica si la primera lata de la
# recta siguiente se pasa por dentro (ahí conviene girar temprano). 0 = off.
DIGITAL_MAP_TURN_HOLD_CM = 0.0
DIGITAL_MAP_TURN_HOLD_INNER_CM = 0.0   # ídem si la 1a lata siguiente va por dentro
# Recta del cajón: el hueco magenta en la pared exterior hace que el paso por
# fuera (verde) + hold normal lleguen pegados a la esquina → MANIOBRA en
# reversa. 0 = mismo hold que el resto; >0 = soltar el giro antes (cm de dF).
DIGITAL_MAP_TURN_HOLD_PARK_CM = 0.0
# Tope del lado exterior (verde) en la recta del cajón, mm de shift. 0 = sin tope.
DIGITAL_MAP_PARK_OUTER_MAX_MM = 0.0
# Tras freeze (mapa conocido): tope del knee al verde en esquinas, mm.
# Sin esto la 2ª vuelta abre hasta la pared exterior. 0 = sin tope.
DIGITAL_MAP_KNOWN_OUTER_CAP_MM = 140.0
# Verde en la boca de la recta siguiente y el giro sigue bloqueado con el
# frontal ya por debajo de esto (cm): la esquina la dobla la línea del mapa
# (prio=1) y el ESP la cuenta por el gyro (GIRO_PI_CUENTA_DEG). 0 = off.
DIGITAL_MAP_PP_TURN_CM = 0.0
# Corrige la pose del mapa con los sonares (L/R contra la pared exterior y la
# isla, frontal contra la pared del fondo). Ver digital_map._wall_fix.
DIGITAL_MAP_WALL_FIX = False
DIGITAL_MAP_WALL_YAW = True    # con WALL_FIX: también el rumbo por la pendiente de la pared
DIGITAL_MAP_ORANGE_BEHIND_MM = None   # p. ej. 1500: cinta vista con along < esto = la esquina de atrás, se ignora

FAR_HINT_ENABLED     = True
FAR_HINT_MIN_AREA_PX = 1200    # área mínima del bbox en cámara para confiar (ruido/falsos positivos)
FAR_HINT_MAX_STEER   = 12.0     # grados máx que puede aportar el hint (<< MAX_STEER_DEG)
FAR_HINT_KP          = 0.015   # ganancia proporcional: grados por px de offset
FAR_HINT_KD          = 0.004   # ganancia derivativa: amortigua saltos por ruido de detección
CAM_CENTER_X         = 320     # centro horizontal del frame de cámara (640/2)

# ─── Líneas de esquina (naranja/azul, ver reglamento WRO) — corner_lines.py ───
# Marcadores FÍSICOS FIJOS del tapete, en cada esquina. Recuperado del
# historial (commit 2ab26e2, revertido junto con un intento incompleto de
# disparo de giro — la detección en sí funcionaba).
# Naranja: NO reutiliza FLOOR_LOWER/UPPER_ORANGE (S>=70 ahí es a propósito
# permisivo porque detect_centerline() lo limpia con apertura/cierre
# morfológico antes de usarlo; corner_lines.py no tiene esa limpieza, así
# que ese umbral daba falsos positivos con ruido disperso). Se usa en su
# lugar la última afinación histórica (commit e59a8f0), más estricta.
# Azul: quitado de la ecuación — daba muchos falsos positivos/negativos y no
# era confiable. Por ahora corner_lines.py solo sigue la línea naranja. Se
# deja el rango medido (ver [HSV banda debajo de naranja] en runtime_nuevo.py)
# por si se retoma más adelante, pero detect_lines() ya no lo usa.
# Value tope subido a 255 (antes 210) para no recortar los reflejos brillantes
# de la cinta naranja bajo la luz de arena -- esos pixeles recortados hacían que
# la corrida contigua cruzara/no-cruzara LINE_MIN_RUN_PX frame a frame y
# 'seen'/near_y parpadearan. Hue se mantiene >=7 para no invadir el rojo de las
# latas; S y V se abren un poco para tolerar sombra/desgaste de la cinta.
# Vision.detect_on: máscaras Red/Green con una LUT de bits (256×1×3 uint8 = 768 B, armada
# sola desde Vision.color_ranges) en vez de un cv2.inRange por rango. Mismas máscaras,
# ~7 % menos en el Mac. False vuelve a cv2.inRange (si en la Pi resulta más lenta).
VISION_LUT = True

# r276 (orillas276): con la cámara tapada por la señal (imagen casi negra, V~20-35) el ruido de
# cuantización se clasificaba Green (H~30, S>70, V~28) y creaba conos verdes c=1.0 sobre el rojo.
# Un blob Green con V mediana < este valor se descarta. 0 = apagado (comportamiento anterior).
# El cono verde real tiene V>=100; sombra fuerte ~60.
VISION_GREEN_V_MIN_MED = 0
# 2026-12-03 (orillas827): V mínimo por píxel de la banda Green (None = el de vision.py, 25). La pared negra sale
# BGR ~(23,28,29) -> H 25-45, S 45-100, V 24-33: con V>=25 entra ~26% de sus px y se pega a la lata (falso 150 en N/T3,
# chico de S/T4 medido 80). cam.bin 822-828: con 40 pasa 2% de la pared; 724 latas reales conservan med 100% / p5 96%.
VISION_GREEN_V_MIN = None
# 2026-12-05: croma mínimo por píxel del verde, S*V/255 = max-min de BGR (0 = apagado). Tras la mudanza la pared negra
# mide BGR ~(35,42,45): croma 8-10 pero S ~50 (relativa a V ~42) y pasaba al verde pegada a la lata (chico verde a 1 m
# no salía). Latas verdes: croma 48-64. cam.bin 1019/1020 con 16: 194/224 verdes vs 116/135; alto -0.7 mm mediana.
VISION_GREEN_CHROMA_MIN = 0
# 2026-12-01: blob Red con tono de madera magenta del cajón (H med envuelta <= Vision.RED_PINK_H_MED, o
# <= RED_PINK_H_MID con B/R alto) se descarta. Ver Vision.RED_REJECT_PINK. False = comportamiento anterior.
VISION_RED_REJECT_PINK = False
VISION_RED_REJECT_DARK = False

LINE_ORANGE_HSV = [(np.array([7, 85, 140]), np.array([18, 200, 255]))]
LINE_BLUE_HSV   = [(np.array([120, 30, 5]), np.array([150, 200, 100]))]   # sin usar por ahora

# NÚCLEO saturado de la cinta naranja — ver corner_lines._core_px_count().
# LINE_ORANGE_HSV (S>=85) no distingue la cinta de una marca café/tostada sobre
# el tapete claro. Medido en orillas820 (~22:46:51, esquiva de verde abortada):
#   trazos del piso  H 11-15  S  86-112  V 152-168   <- lo que disparó la falsa
#   cinta real       H 10-16  S 140-198  V 152-200
# Con S>=140 en una banda de +-LINE_BAND_CHECK_PX la separación es total:
# núcleo 14-221 px en los frames de los 4 giros del run, 0-3 px en los frames
# de la falla (donde la banda ANCHA sí tenía 46-272 px y no filtraba nada).
# 2026-09-10: OJO, esa medición salió del panel BEV del HUD, que tiene la ruta y
# los círculos dibujados encima; con el BEV limpio (orillas831/832) lo "pálido"
# resultó ser la cinta LEJANA y el falso de 820 una clasificación contra una
# horizontal. El núcleo sigue como vía rápida; la cinta pálida entra por
# LINE_ACCEPT_STRIPE (abajo).
# Tope de S en 255 (no 200 como la banda ancha): parte del núcleo real vive
# arriba de 200 y recortarlo bajaba la cuenta a la mitad en las lecturas más
# débiles (f096/f097: 14 -> 22/27 px al abrir el tope).
# 2026-11-09 (carro v2, Pi 5): S 140 -> 115. En la 14:12 (orillas32_bev.bin) la
# cinta a 30-45 cm salía S 80-135 -> núcleo 0, solo entraba como franja sin recta
# y el cajón se forzó sin votos de línea (1062 vs ~1400). Con 115 se sigue desde
# ~60 cm con recta; el piso de esta sede sale S ~60-65.
LINE_CORE_HSV    = [(np.array([7, 115, 140]), np.array([18, 255, 255]))]
LINE_CORE_MIN_PX = 8     # px de núcleo mínimos para aceptar el near_y. Medido en
                         # los 396 frames de orillas820: los grupos de línea REAL
                         # dan núcleo 9-221 px (los tres frames más flojos: 9, 9,
                         # 12) y los tres grupos de línea FALSA (f35-41, f59-67,
                         # f114-120, uno después de cada giro) dan 0-5 px. 8 cae
                         # justo en ese hueco. Subirlo si vuelve
                         # a colarse una línea fantasma; bajarlo si una cinta
                         # desgastada/en sombra deja de verse (mirar `core=` en
                         # el log [LINEA] justo antes de un giro).

# ── Naranja LEJANA (2026-09-10, medido en el BEV limpio de orillas831/832) ──
# La cinta de la esquina que viene se ve desde ~50 cm como una franja delgada
# (2-6 px) y PÁLIDA (S 85-130 -> 0 px de núcleo) que la lente curva en el BEV.
# Con solo la guarda de núcleo se aceptaba ~25 frames antes del giro y el verde
# de la recta siguiente, pegado a esa cinta, se esquivaba (giros 4/8/12).
# Pixeles naranjas pegados a un cono o a la pared magenta NO cuentan como línea
# (el borde de la cuña de un rojo sobre el crema sale naranja pálido). Mismos
# rangos que vision.py (Red/Green) + magenta del estacionamiento.
# 2026-09-16: los topes de V suben igual que en vision.py (en la sede nueva el
# cono cercano llega a V~208). Aquí solo se BORRAN px, así que de más no daña.
LINE_CONE_HSV = [(np.array([0, 150, 40]),   np.array([5, 255, 200])),
                 (np.array([177, 150, 40]), np.array([179, 255, 235])),
                 (np.array([35, 60, 40]),   np.array([75, 255, 200])),
                 (np.array([140, 50, 40]),  np.array([176, 255, 255]))]
LINE_CONE_MASK_KERNEL = 9       # dilatación (px) de esos colores antes de borrar
LINE_ACCEPT_STRIPE    = True    # aceptar sin núcleo si la componente es cinta:
LINE_STRIPE_MIN_LEN   = 40.0    #   largo (4*sigma del eje principal) >= esto
LINE_STRIPE_MAX_THICK = 7.0     #   y grosor (area/largo) <= esto. Medido: cinta
                                #   lejana largo 45-150 / grosor 2-6.
# Clasificación contra la CURVA de la cinta (corner_lines._fit_curve), no contra
# una recta en +-45 px de near_y ni una horizontal.
LINE_CURVE_MIN_PX        = 25    # px mínimos para ajustar la curva
LINE_CURVE_QUAD_MIN_SPAN = 60.0  # con menos largo, recta (sin término cuadrático)
LINE_CURVE_FRAG_PX       = 10.0  # pedazos de la misma cinta partida por un cono
LINE_CLASSIFY_CONE_CENTER = True # clasificar el CENTRO del cono, no su pie
LINE_PROVISIONAL         = True  # lectura cruda de cinta -> puede decir "beyond"
                                 # antes de que la estable se confirme
LINE_PROVISIONAL_MAX_AGE = 8     # la provisional solo manda a beyond latas con menos de
                                 # estos frames en memoria (~0.5 s); las que ya se venían
                                 # viendo esperan a la naranja confirmada. orillas942 v2:
                                 # óvalo del tapete + borde del rojo = cinta falsa, el rojo
                                 # (13 frames) se fue a beyond. Correctas en 942: edad 0-3. 0 = apagado
LINE_PENDING_BEYOND      = True  # cono nuevo del otro lado: no va como `mia`
                                 # mientras vota su primer veredicto
LINE_HORIZ_FALLBACK_MIN_Y = 285.0  # sin curva ni recta: horizontal solo en la boca

# Diagnóstico (NO cambia el manejo): graba el BEV limpio de CADA frame en
# videos_orillas/orillasNNN_bev.bin (ver bev_recorder.py), para re-probar la
# detección de la naranja offline frame por frame. El .avi del HUD no sirve para
# eso: tiene dibujados la ruta, los círculos y la propia línea encima de la cinta,
# y solo 1 de cada 6 frames. ~30 KB por frame (~75-100 MB por corrida):
# apagarlo cuando ya no haga falta.
REC_BEV_CLEAN        = True
REC_BEV_JPEG_QUALITY = 95
# Cuadro de cámara LIMPIO (corregido de color, sin HUD) -> orillasNNN_cam.bin, ver cam_recorder.py.
# Opt-in: apagado por defecto. Solo graba cuadros con rojo o verde en vista y ±REC_CAM_MARGIN cuadros.
REC_CAM_CLEAN        = False
REC_CAM_JPEG_QUALITY = 85
REC_CAM_MARGIN       = 3
# Cortar el .avi y el _bev.bin cuando el carro ya se movió y luego lleva esto sin moverse
# (pose px/py del ACK, umbral REC_STOP_MOV_MM). Antes grababa hasta parar el servicio
# (orillas62: 209 MB). Quieto máximo dentro de una corrida: 2.0 s (62, maniobra del park). None = nunca.
REC_STOP_QUIETO_S = 5.0
REC_STOP_MOV_MM   = 20.0

# ─── INICIO — salida del estacionamiento (solo ronda de obstáculos) ──────────
# Al APRETAR EL BOTÓN (una sola vez) la Pi mide qué fracción del frame es
# magenta/rosa. Si >= PARK_PINK_RATIO_MIN -> manda inicio=1 en cada V2 y el
# ESP32 hace la maniobra de salida (PurePursuit.ino `case INICIO`) antes de
# SIGUIENDO. Debajo del umbral -> arranque normal. La Pi NO hace nada más: el
# pipeline corre igual que siempre y el ESP32 ignora `obs` durante su maniobra.
# Rango ANCHO a propósito (el muro magenta se veía a 3% con un rango estrecho —
# la cámara tira el tono hacia el azul por su blue-gain 1.5x). Es un chequeo de
# "casi todo el frame es de este tono", no una detección fina. Calibrar fino con:
#   python -m pure_pursuit.pick_color --image <frame_dentro_del_cajon>.jpg
# 2026-11-11 (orillas43-45): con luz cálida la pared salió en H 176-178 (en la
# 41 era 155), 1% en rango -> arranque normal sin salir del cajón. Se amplía
# hasta 179 y 0-3 (vuelta del tono). Para que un rojo cercano no cuente, el
# rosa además debe cubrir PARK_PINK_COLS_MIN de las columnas (la pared ocupa
# todo el ancho; en las corridas 35/36/41/44 ningún frame en marcha pasó 0.06).
PARK_PINK_HSV       = [(np.array([135, 45, 25]), np.array([179, 255, 255])),
                       (np.array([0, 45, 25]),   np.array([3, 255, 255]))]
PARK_PINK_RATIO_MIN = 0.15   # fracción del ROI que debe ser magenta
PARK_PINK_COLS_MIN  = 0.60   # fracción de columnas con >=20% de rosa; si no, ratio=0
PARK_PINK_ROI_TOP   = 0.12   # se ignora este % superior del frame (fondo del cuarto)
ROUTE_PARK_FRONT_REF = False  # fusión longitudinal de pared frontal
ROUTE_PARK_LANDMARK_REF = False  # asiento confirmado visto antes del escaneo
ROUTE_PARK_VISION_REF = False  # referencia BEV de las dos maderas para f40
PARK_PINK_SAMPLES   = 15     # frames de warmup a promediar para la decisión
PARK_FORCE_INICIO   = False  # True = manda inicio=1 SIEMPRE (probar la maniobra sin rosa)

LINE_MIN_RUN_PX   = 6   # ancho mínimo de corrida CONTIGUA en una fila para
                          # contar como línea real (no puntos de ruido dispersos)
                          # 2026-09-09: 8 -> 6. A ~55° (giro CCW) la línea de esquina
                          # cruza cada fila del BEV con una corrida corta -> con 8 no
                          # calificaba ninguna fila y 'seen' entraba ~8 frames tarde
                          # en la boca de la esquina (journal 13:59:49: seen salta de
                          # None a near_y=277 de golpe). Esos frames ciegos dejan un
                          # cono de la recta siguiente como `mia` -> RECUPERANDO se
                          # retrasa y el chasis sobre-gira (+46° medido). 6 sigue muy
                          # por encima del ruido disperso (MASK_CLOSE + contigüidad).
LINE_MIN_COL_RUN_PX = 8   # 2026-09-09: idem pero para el escaneo por COLUMNA
                          # (_find_near_line_col). En el giro CCW la naranja se ve
                          # casi vertical -> ninguna FILA junta LINE_MIN_RUN_PX pero
                          # sí hay columnas con corrida vertical larga. De esas
                          # columnas se toma el Y más cercano y detect_lines() se
                          # queda con el mayor (más cerca) entre fila y columna ->
                          # near_y deja de quedarse ~40-60px corto (o en None) en la
                          # boca de la esquina cuando la pista gira a la izquierda.
                          # 8 > 6 porque una columna de ruido vertical es más común
                          # que una fila (bordes de cono, reflejo de cinta); afinar
                          # con el log [LINEA] en el tapete (near_y debe llegar a
                          # ~285 antes de la esquina, no clavarse en ~240).
LINE_MIN_COL_GROUP = 3    # 2026-09-09 (pt2): columnas CONTIGUAS que deben calificar
                          # en _find_near_line_col() para que la lectura cuente.
                          # Una línea real casi vertical es una franja de ~10px de
                          # ancho en BEV (20mm de cinta / MM_PER_PX=2) -> deja varias
                          # columnas seguidas con corrida vertical larga. Una columna
                          # SUELTA no: es borde de cono, reflejo, o dos specks que el
                          # cierre morfológico (5,7) unió en una "corrida" de 8px
                          # (medido en orillas818: n=1 y n=2 columnas reportando
                          # near_y=245/248 sin línea en el piso). 1 = desactivado.
LINE_BAND_CHECK_PX = 20   # +-px alrededor del near_y candidato donde se cuenta masa
LINE_BAND_MIN_PX   = 25   # px naranjas mínimos en esa banda para ACEPTAR el near_y.
                          # 2026-09-09 (pt2): guarda de masa — donde la lectura dice
                          # que cruza la línea tiene que haber línea. Una franja real
                          # deja 80-110px en +-25 incluso pasando bajo la nariz del
                          # carro (medido en orillas818 frames 108/109/121: 110/88/112);
                          # el ruido que disparó la línea falsa dejaba <15. Se prueba
                          # primero el candidato más cercano y, si no tiene masa, el
                          # otro; si ninguno la tiene -> 'no visto' (comportamiento de
                          # antes de que existiera el escaneo por columna).
                          # Subir si siguen apareciendo líneas fantasma; bajar si una
                          # línea real lejana/desgastada deja de verse.
LINE_PROXIMITY_PX = 60   # si el punto más cercano de la línea está a esta
                          # distancia (o menos) del robot en Y-BEV, cuenta como "cerca"

# Ajuste de recta CON PENDIENTE (no solo Y) una vez que near_y ya es estable
# — ver corner_lines._fit_line_near()/OrangeLineTracker. Necesario porque la
# línea puede verse inclinada/diagonal en el BEV, no necesariamente horizontal;
# comparar solo Y contra un obstáculo puede clasificarlo mal si está a una X
# distinta de por donde se ancló la lectura.
LINE_FIT_BAND_PX     = 45   # (2026-08-29: 35 -> 45) +-px alrededor de near_y de donde
                             # se toman pixeles para el ajuste. Se amplió para juntar
                             # los MIN_POINTS antes (línea recién vista, delgada).
LINE_FIT_MIN_POINTS  = 35   # 2026-08-29: 70 -> 35. Con 70, la línea naranja recién
                             # vista (lejos, delgada) no juntaba 70px -> _fit_line_near
                             # devolvía None -> classify() caía al FALLBACK HORIZONTAL
                             # -> un rojo que está PASANDO la esquina caía en "mi recta"
                             # y el carro lo esquivaba (orillas420, reporte del usuario).
                             # 35 permite estimar la pendiente desde los primeros frames;
                             # el EMA de _smooth_line (line_ema=0.35) amortigua el ruido.
LINE_FIT_MAX_SLOPE_DEG = 72  # 2026-08-29: 30 -> 45. Al acercarse a la esquina en ángulo,
                             # o esquivando (chasis ladeado ~20°), la línea SÍ se ve
                             # diagonal en el BEV -> descartar >30° forzaba el horizontal
                             # equivocado. 45° deja pasar la inclinación real sin colar
                             # una vertical de ruido.
                             # 2026-08-31: 45 -> 72. La MISMA línea de esquina se ve a
                             # ~30° en un sentido de vuelta y a ~60° en el otro (el
                             # ángulo con que la cruza el chasis cambia con la
                             # dirección) -> con 45 en medio, un sentido ajustaba bien
                             # y el otro caía SIEMPRE al fallback horizontal
                             # (clasificación mala, el giro no se armaba -- reporte del
                             # usuario). 72 acepta los ~60° reales; una vertical de
                             # ruido (>72°, columna de píxeles / borde de cono) sigue
                             # fuera. DIST_HUBER + MIN_POINTS + EMA + PERSIST_FRAMES
                             # filtran un ajuste malo de un frame suelto.

# ─── Dirección de giro — TurnDirectionTracker ───────────────────────────────
# PRIMARIA: posición lateral de un obstáculo "beyond" (ver corner_lines.py).
#
# La PENDIENTE de la naranja se probó como primaria (2026-08-31) y FALLÓ: el
# `vy` (=line[1]) sigue a la DISTANCIA a la línea, no al sentido de giro —
# distorsión del BEV en campo lejano. En una sola aproximación al 1er giro:
#   near_y=173 (lejos) vy=+170  |  near_y=291 (cerca) vy=-5  |  near_y=318 vy=+126
# Latcheó "L" con la pista girando a la DERECHA. Queda como CONFIRMACIÓN
# opcional, apagada por defecto: si se enciende, solo se lee con la línea
# cerca (near_y >= LINE_DIR_MIN_NEAR_Y) y solo puede VETAR al obstáculo
# (conflicto -> no vota), nunca fijar sola.
LINE_DIR_FROM_SLOPE_ENABLED = False
LINE_DIR_MIN_NEAR_Y    = 285.0   # solo mirar la pendiente con la línea a <=~190mm
LINE_DIR_SLOPE_DEADBAND = 20.0   # |vy| por debajo de esto = no opina

# ─── Suavizado temporal de la línea naranja — ver OrangeLineTracker ───────────
LINE_MASK_CLOSE_KERNEL    = (5, 7)  # cierre morfológico (ancho, alto) sobre la máscara
                                    # naranja antes del run-length: puentea huecos de
                                    # 1-3 px por oclusión parcial / sombra para que un
                                    # segmento real no se parta en dos.
                                    # 2026-09-09: alto 3 -> 7. En el giro CCW la línea
                                    # se ve casi vertical y cada fila cercana al robot
                                    # deja huecos verticales -> un cierre alto rellena
                                    # esos huecos y más filas llegan a LINE_MIN_RUN_PX
                                    # (menos frames ciegos en la boca de la esquina).
LINE_TRACK_PERSIST_FRAMES = 4    # (2026-08-28: 3->6 al doblar fps ~7->~14) frames seguidos que una lectura nueva debe repetirse
                                 # (mismo 'seen', near_y dentro de tolerancia) antes de
                                 # aceptarla como estado estable.
                                 # 2026-09-09: 6 -> 4. En la diagonal a ~55° el near_y
                                 # crudo salta >TOLERANCE_PX cada frame -> con 6 nunca
                                 # se satisface y self.stable se CONGELA (journal
                                 # 13:59:51: near_y clavado en 272.39125326987613 ~15
                                 # frames). 4 + TOLERANCE 30 deja que el tracker siga
                                 # una línea inclinada que se mueve.
LINE_TRACK_TOLERANCE_PX   = 30   # (antes 15, luego 20) margen en near_y para seguir contando la
                                 # misma lectura como "la misma" entre frames.
                                 # 2026-09-09: 20 -> 30 (ver PERSIST_FRAMES).
LINE_TRACK_HOLD_FRAMES    = 6    # (2026-08-28: 2->4 al doblar fps ~7->~14) si 'seen' se pierde, cuántos frames se mantiene la
                                 # última línea estable antes de darla por perdida
                                 # (absorbe dropouts cortos). 0 = soltar de inmediato.
                                 # 2026-09-09: 4 -> 6. A ~55° la línea desaparece 1-2
                                 # frames seguido en plena curva (journal 14:00:04:
                                 # seen:False toda la 2a mitad del giro) -> coastear
                                 # en el último valor en vez de tirar seen:False.
LINE_TRACK_NEAR_Y_EMA     = 0.4  # peso de la lectura nueva al mezclar near_y (EMA).
                                 # 1.0 = sin suavizado. Sube a 0.7 automáticamente cuando
                                 # la línea se ACERCA (near_y crece) para no frenar un
                                 # dato relevante para frenar/clasificar.
LINE_TRACK_LINE_EMA       = 0.35 # idem para los extremos de la recta con pendiente:
                                 # amortigua el "baile" de la diagonal frame a frame.

# ── Dead-reckon de la línea naranja (clasificación mía / siguiente-recta) ──
# Si la línea se pierde de vista CERCA de la esquina (chasis ladeado tras una
# recuperación suave), sin ella runtime clasifica TODO como `mia` y el carro
# intenta esquivar el rojo del SIGUIENTE tramo en la boca de la esquina (bug
# 2026-09-07, "siempre la misma vuelta"). Tras el hold del tracker, se estima
# near_y unos frames marchándola por ds_px. GUARDAS (todas):
#  - solo si la última lectura REAL tuvo near_y >= MIN_ANCHOR_Y -> proyección
#    BEV fiable (una línea vista de LEJOS, near_y chico, es basura -> NO se
#    estima, comportamiento actual). Cubre "la venía viendo de lejos, esquivé,
#    la perdí" -> no genera línea fantasma.
#  - solo MAX_FRAMES frames sin re-verla -> acota el error acumulado del ds_px.
#  - nunca en el cooldown post-giro ni tras un reset del tracker (línea pre-giro
#    no aplica a la recta nueva).
#  - la línea ESTIMADA solo puede clasificar `beyond` (diferir la esquiva),
#    NUNCA `mia` -> si se equivoca, el peor caso es "no esquiva algo que debía"
#    (lo agarra la maniobra / el siguiente tramo), nunca "esquiva en la boca de
#    la esquina" (fatal). Ver OrangeLineTracker.classify().
ORANGE_DR_MIN_ANCHOR_Y = 240.0   # px BEV; la línea real debió estar al menos así de cerca
ORANGE_DR_MAX_FRAMES   = 8       # frames que se estima sin volver a verla (si NO latcheó)
ORANGE_DR_LATCH_Y      = 290.0   # px BEV; si la línea real llegó a estar ASÍ de cerca ("boca
                                 # de esquina") antes de perderse -> LATCH: no expira a los
                                 # MAX_FRAMES, se mantiene marcada hasta el giro (todo lo que
                                 # se vea después es siguiente segmento). La detección real
                                 # de una línea nueva la re-ancla / la suelta.
ORANGE_POST_TURN_CD_FRAMES = 40  # tras reset() del tracker (giro): ignora TODA lectura de
                                 # naranja estos frames -- la que se ve recién girado suele
                                 # ser la del giro que se acaba de hacer.
                                 # 2026-09-08: 12 -> 20. Y runtime lo RE-ARMA cada frame
                                 # mientras _is_turning (line_tracker.hold_cooldown()), así
                                 # que los N frames cuentan desde que TERMINA la maniobra,
                                 # no desde que arranca.
                                 # 2026-09-08 pt2: 20 -> 40. Con 20 (~1.3s @16fps) la línea
                                 # del giro que se acaba de hacer queda ARRASTRÁNDOSE en el
                                 # borde inferior del BEV; ~2s después de "Giro terminado"
                                 # (cooldown ya vencido) la cámara la re-agarra como fit
                                 # REAL a near_y~319 -> LATCH (>=290) -> se congela 34
                                 # frames dead_reckoned -> un VERDE de esa recta cae
                                 # `beyond` 24 frames seguidos y NO se esquiva (orillas783).
                                 # 40 (~2.5s) cubre hasta que el carro se aleja y la vieja
                                 # sale del cuadro / cae bajo ORANGE_DR_MIN_ANCHOR_Y(240).

# Frames tras TERMINAR un giro durante los cuales NO se filtra por la línea
# naranja (todo cuenta como "mi recta", sin excepción) — justo al salir de
# un giro, OrangeLineTracker se reseteó y apenas está re-acumulando lecturas
# sobre la recta nueva; un obstáculo real recién detectado ahí no debe
# arriesgarse a que se clasifique "más allá" por una lectura de línea que
# todavía no se estabilizó sobre datos reales de esta recta.
# 2026-08-28: 10->20 al pasar el pipeline de ~7fps a ~14fps (misma ventana en seg).
# 2026-09-17 (orillas1063 tc=8): 20->60. Tras el giro 8 el carro esquivó un verde
# y, DURANTE la recuperación (est=R, ~48 frames después del giro), el barrido de
# rumbo re-vio la cinta naranja del giro que ACABABA de salir -> _find_near_line_col
# la enganchó (near_y=320 fijo, blob 40x25) -> el rojo de esta recta apareció en
# y=281 < 320 y se clasificó `beyond` desde el 1er frame -> no lo esquivó. El
# cooldown de 20 ya había expirado a los 48 frames. La recta giro8->giro9 dura
# ~180 frames y la naranja REAL del siguiente corner sale al final, así que 60
# tapa la cinta vieja sin tapar la buena. Si reaparece con una esquiva aún más
# tardía tras el giro, súbelo más (o suprime la naranja también durante est=R).
TURN_RECOVERY_FRAMES = 60

# Clasificación "mía" / "más allá" de la línea naranja
# (obstacle_memory.classify_and_split): NO es un latch permanente. Cada frame se
# re-evalúa contra la línea, pero para CAMBIAR el veredicto de un objeto hace
# falta que el nuevo salga N frames seguidos -- histéresis asimétrica:
#   - pasar a "mía" (empezar a esquivar algo que se estaba ignorando): pocos
#     frames. Es el lado SEGURO del error (esquivar de más < chocar de menos), y
#     recupera rápido de un "más allá" que se fijó por una mala lectura de línea.
#   - pasar a "más allá" (dejar de esquivar): más frames. Un tramo corto de
#     lectura de línea ruidosa no debe abandonar una esquiva a medias -- ese era
#     el motivo original de la clasificación pegajosa.
# 2026-08-28: duplicados (3->6, 6->12) al pasar el pipeline de ~7fps a ~14fps.
LINE_CLASSIFY_FRAMES_TO_MINE   = 6
LINE_CLASSIFY_FRAMES_TO_BEYOND = 12
# 2026-08-29: veredicto por PRIMERA vez de un obstáculo sin clasificar
# (o.beyond is None). Antes, un obstáculo nuevo era "mío" AL INSTANTE pero
# "siguiente recta" tardaba TO_BEYOND(12) -> un rojo que estaba pasando la
# esquina se esquivaba ~1s antes de corregirse (orillas420). Este umbral chico
# aplica SOLO al primer veredicto; cambiar uno ya fijado sigue usando 6/12.
LINE_CLASSIFY_FRAMES_FIRST     = 4

# ─── Protocolo serial ESP32 ───────────────────────────────────────────────────
# Cuando pp=1:  ESP32 usa ppSteerGain=60  →  obs=steer_deg/60
# Cuando pp=0:  ESP32 usa visionSteerGain=80  (comportamiento V1 actual)
PP_STEER_GAIN     = MAX_STEER_DEG   # 60.0
# Grados de servo por grado de rueda. El PP calcula ángulo de RUEDA y el ESP lo
# escribe como SERVO 1:1, pero en el carro v2 71° de servo = 44.54° de rueda
# (0.627 rueda/servo): el carro gira ~63 % de lo que pide el PP. 1.0 = sin
# corregir (como siempre); SERVO_FULL_LOCK_CMD_DEG / MAX_WHEEL_STEER_DEG = 1.594.
PP_SERVO_PER_WHEEL = 1.0

# ─── Modo ruta (ring_route) ───────────────────────────────────────────────────
# Con el mapa de señales completo (las 4 rectas), la vuelta se planea una vez
# como curva en mm y se sigue con pure pursuit sobre la pose por odometría
# (prio=1: el ESP aplica el steer sin gyro-hold ni PID de pared).
ROUTE_FOLLOW = False
ROUTE_LOOKAHEAD_MM = 200.0
ROUTE_LOOKAHEAD_STRAIGHT_MM = None   # mm: lookahead en recta (rumbo de la ruta cambia < ROUTE_LOOKAHEAD_STRAIGHT_DEG hasta ahí); None = siempre ROUTE_LOOKAHEAD_MM
ROUTE_LOOKAHEAD_STRAIGHT_DEG = 6.0
# Castigo a la curvatura en la ruta (por mm · κ²): más alto = curvas más abiertas.
ROUTE_W_KAPPA = 3.0e4
ROUTE_FAST_PLAN = True  # planificador más barato, misma ruta bit a bit que False: DP nativa con G/MASK transpuestos, malla en caché, madera del cajón solo en poses cercanas, lock infactible descartado sin DP (los reintentos reusan el cálculo siempre)
ROUTE_WARM_PLAN = False  # al crear RouteMode, llena las cachés de la DP de CW y CCW (el primer plan tarda ~2 s en la Pi 5)
ROUTE_D_STEP = 20.0  # paso lateral (mm) de la malla del planificador, RouteParams.d_step (10: diagonales más rectas, ~5x más lento)
# Frames que se adelanta la pose de odometría (llega atrasada por el UART).
# 0: con la pose atrasada la predicción frame a frame resultó ruidosa (peor).
ROUTE_PREDICT_FRAMES = 0.0
# El ESP sigue la ruta él mismo (RTB/RTP/RTE + rt=1,rtx,rty,rth en el V2), con
# su odometría a la velocidad del loop. False: el steer lo calcula la Pi.
ROUTE_ON_ESP = True
# Localización EKF (localizer.py): odometría + distancias contra el mapa conocido.
ROUTE_LOCALIZER = True
# Vuelta 1 en modo ruta (mapa incompleto, route_mode.py): asientos sin ver =
# obstáculos sin lado; vacío tras ROUTE_EMPTY_FRAMES frames a buena vista
# (ROUTE_VIEW_*); frena si el próximo sin resolver está cerca sobre la ruta.
ROUTE_LAP1 = True
ROUTE_EMPTY_FRAMES = 16
ROUTE_CARD_X2_DEDUCE = False   # apagado: con carta única X2, un candidato único marcaba vacío el resto; un falso color podía vaciar señales reales
ROUTE_VIEW_HALF_DEG = 45.0
ROUTE_VIEW_MAX_MM = 550.0
# Planificador (ring_route.RouteParams): premio por estación que ve un asiento sin ver y castigo por pasar lejos de él
ROUTE_W_VISIBLE = 60.0
ROUTE_W_UNKNOWN_NEAR = 1.5
ROUTE_L1_ISLAND_MM = 350.0   # vuelta 1 (asientos sin ver): castigo blando en las rectas a menos de esto de la isla (eje); 0 = apagado
ROUTE_L1_GAP = False          # vuelta 1 (1<=tc<4, asientos sin ver) sin DP: centro del carril + punto medio señal-pared (RR.plan_gap); no cabe -> DP
ROUTE_L1_GAP_APEX_MM = 250.0  # ROUTE_L1_GAP: d (a la isla) del ápice de cada esquina
ROUTE_L1_GAP_RAMP_R_MM = 400.0  # ROUTE_L1_GAP: radio de las rampas de regreso al centro del carril
ROUTE_L1_GAP2 = False         # vuelta 1: con señal a la vista, el ESP (modo Q) va al punto medio cara-pared medido desde el carro (pie crudo + ToF)
ROUTE_L1_GAP2_RANGE_MM = 1000.0  # ROUTE_L1_GAP2: alcance (adelante del eje trasero) de la señal que manda
ROUTE_L1_W_ISLAND = 20.0
ROUTE_SUAVIZA_MM = 110.0       # gemelo 12-10 (con PP 340): 0/66 1/66 0/18 y 0/66 2/66 vs C 0 1 0 · 0 3, 3v −0.07..−0.35 s. >0: la ruta de la DP se abre a la de curvatura mínima con esta holgura (110); mapa completo
ROUTE_SUAVIZA_FIJA = False     # holgura exigida al suavizar fija desde la DP (sin trinquete)
ROUTE_SUAVIZA_EXTRA_MM = 0.0   # con FIJA: holgura de más exigida donde la DP pasa justa (abre junto a señales)
ROUTE_SUAVIZA_PP_MM = 340.0    # >0: no abrir donde el seguidor simulado (lookahead) pasa más cerca de una señal que con la DP
ROUTE_SUAVIZA_L1 = False       # lo mismo en la vuelta 1 (tc >= 1)
ROUTE_DP_VIEW_MIN_MM = 250.0    # vista que premia la DP para asientos sin ver (vuelta 1)
ROUTE_DP_VIEW_MAX_MM = 550.0    # orillas542: 1000 (alcance de SURPRISE_SPECIAL_MAX) muestra el verde 50 de E/T1 desde ~810 mm
ROUTE_DP_VIEW_HALF_DEG = 40.0
# Vuelta 1, asientos sin ver (esquiva 12-09, opt-in): ROUTE_DP_W_DODGE castiga llegar al alcance de confirmación
# (FROM..TO mm adelante del eje) desde un carril que no alcanza los dos lados de paso (|d - d_asiento| + margen > OK);
# ROUTE_DP_W_VIEW_FAR castiga los estados con ese asiento fuera del campo de la cámara (salir de la esquina mirando la recta).
ROUTE_DP_W_DODGE = 0.0
ROUTE_DP_DODGE_OK_MM = 260.0
ROUTE_DP_DODGE_FROM_MM = 600.0
ROUTE_DP_DODGE_TO_MM = 1400.0
ROUTE_DP_W_VIEW_FAR = 0.0
ROUTE_DP_VIEW_FAR_ENTRY = False   # True: el castigo de vista solo antes de la 1a fila sin ver de cada recta (esquina de entrada)
# Esquina tipo rival (esquiva 12-10, opt-in): 1 = solo rectas con asientos sin ver, 2 = siempre. Asientos sin ver de esas
# rectas sin obstáculo duro (lado hasta confirmar; tope sin_ver sigue) y centro del pasillo ±BAND entre U0 y U1 (along).
ROUTE_DP_RIVAL_CORNER = 0
ROUTE_DP_W_CENTER = 40.0
ROUTE_DP_CENTER_BAND_MM = 80.0
ROUTE_DP_CENTER_U0_MM = 600.0
ROUTE_DP_CENTER_U1_MM = 1600.0
ROUTE_DP_VIEW_FAR_HALF_DEG = 35.0
ROUTE_STOP_MM = 750.0
ROUTE_SLOWDOWN_MM = 1300.0
ROUTE_SLOW_PWM = 100
ROUTE_BLIND_PWM = None   # tope antes de fijar el avance del cajón (arranque ciego); None = ROUTE_SLOW_PWM
# 2026-11-09 (corrida 13:26): antes de ubicar el cajón la cámara no entra al mapa. Tope de PWM en ese
# tramo, alto (rv=0, hasta ROUTE_PREFIX_STOP_FRAMES cuadros; luego ROUTE_SLOW_PWM) si el frontal ve algo a
# menos de ROUTE_PREFIX_STOP_CM, y sin evidencia para el cajón con el frontal pegado (odometría patinando).
ROUTE_PREFIX_PWM = 130
ROUTE_LATE_CONF_PRE_SEEN = True  # la señal del cajón vista antes del arranque (prefijo, mismo color) no cuenta como confirmada tarde
ROUTE_FIX_UNIQUE_PREFIX_SEAT = False  # CCW: ancla la pose con una señal estable y un único asiento posible
ROUTE_FIX_SEAT_PICK_LOGP = 3.0  # 2 asientos posibles: elige el que la masa ToF prefiere por >= esto (log); None = ninguno
ROUTE_FIX_CAM_SEAT_MARGIN = None  # reales 662/663: movió el cajón de la orilla 1000 a 1685 (-178 -> +685) y chocó en tc=1 las dos; era 8.0. al fijar: si cámara (latas en asientos legales)+ToF prefieren otro δ por >= esto (log) y >100 mm, manda; None = no
ROUTE_FIX_CAM_RESID = None  # opt-in dict {"min_n":8,"iqr":60,"min":60,"max":250}: al fijar sin cinta (<3 votos), corre la POSE por la mediana del residuo a lo largo del eje de los pies vistos (250-900 mm) contra su asiento único (gemelo acomodo 8: S/X1R vista ~150 mm corrida, ToF masa 0.52 mal)
ROUTE_FIX_SEAT_ODO_OVER_MM = 0.0  # asiento único: tolera que la odometría de la salida se pase hasta esto (orillas360: 355)
ROUTE_FIX_BLUE_RANGE_MARGIN_MM = None  # margen propio del voto azul (None = el de la naranja); orillas363: la odometría se pasó ~430
ROUTE_PREFIX_STOP_CM = 40.0
ROUTE_PREFIX_STOP_FRAMES = 20
ROUTE_FIX_STUCK_DF_CM = 12.0
# Prueba de la salida del cajón: si este archivo existe en la Pi, el carro se para al
# ubicar el cajón y escribe [PRUEBA] con lo que cree (touch para armarla, rm para quitarla).
ROUTE_PRUEBA_CAJON_FILE = "/home/user/prueba_cajon"
# Ubicación del cajón con ToF (carro v2, sin ultrasónicos): lecturas por sensor más
# allá de esto no votan (el frontal lee ~20 cm largo pasando 50 cm y le pega a los
# bloques). None = modelo viejo de ultrasónico (119 cm, sin eco = evidencia).
# El frontal no vota (0): en Long lee +3 cm a 30 cm y +19 a 60 con ±7-20 de ruido, y el
# firmware tira el 57-68 % (status 2/7). Con el frontal real en el gemelo, s23 ubicaba el
# cajón a −555 (verdad −43) y chocaba a los 3 s; sin él la naranja lo pone a −64.
ROUTE_FIX_TOF_MAX_MM = {"dF": 0.0, "dL": 500.0, "dR": 500.0}
ROUTE_FIX_TOF_GEOM = None   # (medio cono°, incidencia máx°) del ToF en StartFix; None = modelo de sonar
ROUTE_FIX_TOF_CAL = None   # {clave: ([leído...], [real...])} curva medida del ToF (calib 2026-10-19 frontal: [332,787,1217,1690] -> [300,600,1000,1500])
# Voto de la naranja por pixeles de cinta (corner_lines._center_pix): mínimo de pixeles.
ROUTE_FIX_LINE_MIN_PIX = 25
# True = solo pixeles de cinta del frame (sin respaldo de la recta ajustada sostenida).
ROUTE_FIX_LINE_PIX = True
# Voto por pixeles solo con el rumbo a <= ANG de la recta y girando <= TURN grados entre la imagen y ahora.
ROUTE_FIX_PIX_MAX_ANG_DEG = 60.0   # 25 -> 60 (2026-11-12): con la S del cajón el carro llega a la cinta a 45-55° y con 25 no votaba (gemelo s2/s6/s9/s20 sin voto: error -300..+340). Antes 15 -> 25 (2026-11-11): el carro sale del cajón a 15-18° y con 15 tiraba todos los votos (gemelo 40 fps: cajón a ciegas 4/16 -> 2/16, error máx 366 -> 168 mm, 12 giros 10/16 -> 12/16)
ROUTE_FIX_PIX_MAX_TURN_DEG = 10.0   # 3 -> 10 (2026-11-12): la naranja aparece cuando el carro aún sale de la S del cajón girando ~1.5°/ACK; en los 5 frames de lag gira 4-9° y con 3 se tiraban todos los votos (orillas59/60: 0 votos -> cajón forzado a la media +348, real ~+230; la 58 pasó 1 voto de 2.9° y salió bien). La línea va casi perpendicular a la recta: el error de rumbo apenas mueve el δ
# Pixeles solo si la cinta cruza la recta con |n·a| >= esto (≈45°); si no, la recta ajustada de siempre.
ROUTE_FIX_PIX_RAW = True   # True: vota con los pixeles de cinta del frame aunque el tracker aún no la dé por vista (persist)
ROUTE_FIX_FORCE_WAIT_MM = 250.0   # >0: al llegar al final supuesto de la recta con la cinta vista pero sin votos, esperar este avance antes de forzar
ROUTE_FIX_WAIT_FRAMES = None   # tope en cuadros de _force_wait (parado, la distancia no crece); None = solo distancia
ROUTE_FIX_PENDING_FRAMES = None   # cuadros que se espera evidencia en vez de forzar con la media plana (sin cinta y masa < PENDING_MASS); None = fuerza ya
ROUTE_FIX_PENDING_MASS = 0.1
ROUTE_PROFILE_LEFT_K_FACTOR = None   # perfil de velocidad: multiplica |kappa| de giros a la izquierda (a_lat der/izq medido 2750/2400 = 1.146); None = simétrico
ROUTE_FIX_PENDING_CREEP_PWM = None   # mientras espera, tope mínimo de PWM para avanzar y ver la cinta; None = sin avance
ROUTE_FIX_PIX_MIN_NA = 0.7
# Voto del cajón por LÍNEA (route_mode.pix_line_delta, 2026-11-21): en vez de la mediana de los pixeles
# naranjas, la ventana de ROUTE_FIX_PIX_LINE_W_MM (a lo largo del eje de la recta) con más pixeles, probando
# rumbos BNO ±ROUTE_FIX_PIX_LINE_DH_DEG; vale si esos pixeles cubren >= ROUTE_FIX_PIX_LINE_SPAN_MM de cinta.
# Usa todos los pixeles naranjas de la franja (corner_lines `_pix_all`), aunque el tracker no acepte la cinta.
ROUTE_FIX_PIX_LINE = False
ROUTE_FIX_PIX_LINE_W_MM = 30.0
ROUTE_FIX_PIX_LINE_SPAN_MM = 100.0
ROUTE_FIX_PIX_LINE_DH_DEG = 6.0
ROUTE_FIX_PIX_LINE_DH_STEP = 1.0
ROUTE_FIX_PIX_LINE_MIN_NA = 0.45
LINE_PIX_FAR_MM = 600.0   # tope lejano (mm del eje trasero) de la franja de pixeles del voto (corner_lines._center_pix)
ROUTE_FIX_LINE_WEIGH_TOF = False  # conserva la cinta con ToF disperso y prefiere el pico firme ante un voto aislado fuera de rango
# Decide con la cinta en cuanto sus últimos N votos cuadran (IQR <= esto); None = espera al final de la recta.
ROUTE_FIX_EARLY_GEOMETRIC_LINE = False  # tres vistas coherentes de la recta de cinta antes del primer giro
ROUTE_FIX_LINE_DECIDE_N = 5
ROUTE_FIX_LINE_DECIDE_IQR_MM = 60.0
ROUTE_FIX_LINE_DECIDE_SPAN_MM = None   # rango máx de esos votos (None = sin chequeo)
ROUTE_FIX_LINE_FRESH = None   # True: el voto por recta solo con la cinta vista en este frame (no la sostenida)
# Arranque ciego en est=INICIO: la cinta viva sigue en el BEV pero corner_lines no extraía pix (in_turn_cooldown).
ROUTE_FIX_PIX_AT_INICIO = False
ROUTE_FIX_RAW_TAPE_GEOMETRY = False  # permite ajustar la cinta de arranque sin esperar al tracker
LINE_PIX_INICIO_HALF_COLS = 200   # banda lateral más ancha en INICIO (cinta vista por columna lejana)
ROUTE_FIX_PIX_INICIO_MIN_Y = 150.0   # px BEV: no votar pix_line en INICIO si la cinta queda pegada al robot
ROUTE_FIX_PIX_INICIO_MAX_BAND = 750  # masas enormes de naranja en el BEV (p. ej. fila entera) no son cinta de esquina
# True: pix_line en INICIO solo si ToF aún no informa (s34); con sonar ya informativo (s3/s5) no pisa el pico.
ROUTE_FIX_PIX_INICIO_IF_TOF_WEAK = False
ROUTE_FIX_PIX_INICIO_TOF_MASS_MAX = 0.2   # con masa ≥ esto y lecturas, ToF cuenta como decidido
ROUTE_FIX_PIX_DELTA_BIAS_MM = 0.0   # suma al δ de votos pix_line (sesgo BEV calibrada, ver bev_calib PnP)
# Con ROUTE_FIX_PIX_AT_INICIO: mediana pix solo si el rumbo está alineado a la recta del cajón (maniobras ~40-60° no).
ROUTE_FIX_PIX_BLIND_MAX_HEADING_DEG = 28.0
# Cinta casi paralela (|n·a| alto) y |δ| pequeño: umbral de rumbo más alto (salida W/S ~41°; maniobras ~226° no).
ROUTE_FIX_PIX_BLIND_MAX_HEADING_ALIGNED_DEG = None
ROUTE_FIX_PIX_BLIND_ALIGNED_MAX_D_MM = 150.0
# Sin votos de cinta: no forzar por ToF si el δ supera esto (gemelo s20/s32).
ROUTE_FIX_FORCE_MAX_NO_LINE_MM = None
# Rechaza votos recta que discrepan de pix o de una serie recta con drift; prefiere pix al decidir.
ROUTE_FIX_LINE_VOTE_REJECT = False
ROUTE_FIX_LINE_VOTE_K_MAD = 2.5
ROUTE_FIX_LINE_RECTA_DRIFT_MM = 40.0
ROUTE_FIX_FORCE_RECTA_TOF_GAP_MM = None  # a más de esta distancia, un pico firme gana a 1–2 votos de recta
ROUTE_FIX_FORCE_BLEND_MM = None   # forzado con 1-2 votos de cinta: promedia con el pico del sonar (masa ≥0.2) si están a ≤ esto
ROUTE_FIX_FWD_ADD_MM = 0.0   # número o {"CW":mm,"CCW":mm}: mm que se suman al avance (BEV->mundo) de los votos de cinta de StartFix; corrige el sesgo +37 mm de la cinta (gemelo N20)
ROUTE_LOC_HOLD_AT_START = None   # True: sin corrección del localizador mientras la odometría sigue en 0 (parado en el cajón)
ROUTE_EXIT_UNSEEN_PWM = None  # recta de salida del cajón (tc=0): tope cerca de asientos sin ver; None = ROUTE_UNSEEN_PWM
ROUTE_UNSEEN_PWM = None  # tope cerca de un asiento sin ver (None = ROUTE_SLOW_PWM)
ROUTE_LATE_CONF_MM = None   # vuelta 1: asiento confirmado (o cambiado) a menos de esto de la cámara = tarde (orillas545)
ROUTE_LATE_CONF_PWM = None  # tope de PWM hasta pasar un asiento confirmado tarde
ROUTE_PARK_EXIT_SIGN_PWM = 170  # tc 0: tope hasta pasar la señal de la recta del cajón (739-747 la esquivaba a 0.8-1.0 m/s, 47-99 mm). None = sin tope
ROUTE_LATE_CONF_RELEASE_CTE_MM = None  # suelta el tope de confirmado tarde con el ESP ya en la ruta nueva y |cte| < esto
ROUTE_LATE_CONF_RELEASE = False  # suelta ese tope cuando el ESP ya sigue la ruta nueva y libra la señal (holgura + |cte|)
ROUTE_LATE_DODGE_CTE_MM = 0.0  # >0: con un asiento confirmado tarde y |cte| >= esto, ld=1 (el ESP multiplica la rueda por RUTA_TARDE_GANANCIA); sale a la mitad. orillas828
ROUTE_FAR_MM = None        # carro a más de esto de la ruta vigente (Pi) = lejos: tope ROUTE_FAR_PWM hasta bajar de ROUTE_FAR_RELEASE_MM (orillas748)
ROUTE_FAR_RELEASE_MM = 100.0
ROUTE_FAR_PWM = None
# Corrección fuerte: la rueda de la Pi se aparta de la que pide la curvatura de la ruta (rumbo/cte por un replan o
# un salto de pose) más de ROUTE_CORR_EXCESS_DEG -> tope ROUTE_CORR_PWM; se suelta ROUTE_CORR_HOLD_S después.
# orillas774: N/T2R confirmado a ~900 mm con el carro ya doblando a la izquierda (ruta vieja); ruta nueva recta por
# fuera, la rueda pidió +23..+31° con el tope de "sin ver" ya suelto, aceleró 0.76->0.94 m/s, derrapó 0.3 s
# (volante a tope y siguió girando a la izquierda), agarró de golpe y se fue a la pared N a 1.07 m/s.
# Desde qué esquina se planea el final con hug (None = ROUTE_FINAL_TC). orillas776-779: con 11 el replan "hug" caía al
# salir a la recta N de la vuelta 3, a 1.1-1.3 m/s y junto con la corrección tR de esa recta (dy -107/-114): la ruta
# nueva hacía una S de ~200 mm desde la boca del carro y el carro oscilaba (wallPanic). Con 9 se replanea en la recta S.
ROUTE_FINAL_HUG_TC = None
ROUTE_L1_A_LAT_MM_S2 = None   # perfil de la vuelta 1 (1<=tc<4); None = ROUTE_PROFILE_A_LAT_MM_S2. No cambia la forma de la ruta
ROUTE_L23_PROFILE_LOOKAHEAD_MM = None  # vueltas 2-3: lookahead de la κ de pursuit del perfil (ESP usa 340); None = ROUTE_LOOKAHEAD_MM
ROUTE_L1_PURSUIT_KAPPA = False   # vuelta 1: el perfil mide la curva con la κ del pure pursuit (como la vuelta 2), no con la κ cruda
ROUTE_CORR_EXCESS_DEG = None
ROUTE_CORR_PWM = 150
ROUTE_CORR_HOLD_S = 0.6
ROUTE_CORR_CTE_MIN_MM = None  # opt-in: el tope de corrección solo si |cte| > esto
ROUTE_CORR_ROUTE_MAX_DEG = None  # solo donde la ruta va casi recta (|rueda de la ruta| <= esto)
ROUTE_TF_RAMP_MM_S = None   # correcciones de pose al ESP en rampa (mm/s); None = de golpe (orillas750-757 recta N vuelta 3)
ROUTE_TF_RAMP_DEG_S = 10.0
ROUTE_TF_RAMP_MAX_MM = 400.0
ROUTE_LOCK_FALLBACK_ANCHOR = False  # lock infactible: replanear desde la pose del carro antes que una ruta libre (orillas748)
# Vuelta 1: tope si la ruta pasa por el lado de la pared de un asiento exterior sin ver
# (dentro de ROUTE_SLOWDOWN_MM). None = apagado.
ROUTE_UNSEEN_WALL_PWM = None
ROUTE_CTE_PWM = None     # tope lejos de la ruta (None = ROUTE_SLOW_PWM)
ROUTE_UPLOAD_PWM = None  # tope mientras sube la ruta al ESP (None = ROUTE_SLOW_PWM)
# Tope de PWM en la vuelta 1 mientras quede algún asiento sin resolver.
ROUTE_LAP1_PWM = 120
# Aplica las reglas de la recta también con el color provisional: un replan por señal en vez de dos.
ROUTE_PROV_RULES = False
# Señal medio vista (color provisional, sin confirmar): la ruta esquiva también la otra fila de su
# columna con el mismo color, descarta por regla la X de en medio, y esos asientos ya no frenan.
ROUTE_HALF_SEEN = True
SALIDA_UN_ASIENTO = False  # salida_cajon: un solo bin por lado en la ventana (orillas513)
ROUTE_REPLAN_STALE_MAP = False  # reintento con asientos congelados contradictorios y tope al interrumpir una carga estrecha
ROUTE_REPLAN_V2 = True   # True: un replan al llegar a tc 4 aunque el mapa ya esté completo (ancla nueva para V2-3)
ROUTE_SKIP_UNKNOWN_SHRINK = True  # no recalcula si lo único nuevo es un asiento desconocido visto vacío (738/739: mismas señales, plan nuevo)
ROUTE_CONF_GHOST_TC = 4   # vuelta 1 (tc < esto): la señal confirmada también esquiva la otra fila de su columna si la mediana lateral cae a <= ROUTE_CONF_GHOST_TOL_MM; None = apagado
ROUTE_CONF_GHOST_TOL_MM = 150.0
ROUTE_COLUMN_CONFLICT = False   # provisional/fantasma que contradice el color de la confirmada de su columna toma ese color (run 182)
ROUTE_GHOST_HOLD_TC = 4   # desde qué esquina rige ROUTE_GHOST_HOLD_MM (vuelta 1 los fantasmas sí deben entrar cerca)
ROUTE_GHOST_HOLD_MM = None   # fantasma de fila a menos de esto (mm) del carro: no entra ni sale del plan (run 180: N/X1R parpadeando a media recta); None = apagado
ROUTE_COL_GHOST_TC = None   # tc < esto: detecciones que ninguna señal conocida explica (>250 mm de todas) dejan como obstáculo los asientos de su fila a <= ROUTE_COL_GHOST_TOL_MM (orillas110/111: E/X1 tomado como E/T1); None = apagado
ROUTE_COL_GHOST_TOL_MM = 320.0
ROUTE_COL_GHOST_FAR_MM = 250.0   # una detección es "sin explicar" si queda a más de esto de toda señal conocida de su color
ROUTE_GHOST_FALLBACK = False   # fantasmas de fila: si el plan con ellos es infactible, se planea sin ellos
ROUTE_PROV_FALLBACK = False   # plan infactible: último intento sin los colores provisionales (orillas812)
# Filas posibles de una señal medio vista: las que quedan a <= esto de la mediana lateral observada
# (filas a 200 mm: 150 = las dos si la mediana cae en la mitad central del hueco).
ROUTE_HALF_ROW_TOL_MM = 150.0
# DigitalMap: corrige a lo largo lo que ve la cámara con la cinta naranja vista contra la de verdad
# (orillas50: verde E/X2 votado en E/T2 con la pose ~300 mm corrida tras el giro).
# Votos de latas a más de este ángulo del eje del carro se ignoran (orillas50/52: verde de E/X votado en E/T4
# saliendo de la esquina). Replays reales 48/50/52: 20° deja todo igual y arregla E/X2; 25° no basta.
DIGITAL_MAP_VOTE_MAX_BEARING_DEG = 20.0
DIGITAL_MAP_VOTE_SIDE_MISALIGN_DEG = 25.0   # ...solo si además el rumbo difiere de su recta más que esto
DIGITAL_MAP_LINE_ALONG_FIX = False   # apagado: en el gemelo la medida se va de ~0 a -180 mm al acercarse a la cinta (sesgo de proyección), 2/6 semillas chocan
DIGITAL_MAP_LINE_FIX_MATCH_MM = 300.0   # distancia media máx. de la cinta vista al segmento de la cinta de verdad
DIGITAL_MAP_LINE_FIX_MAX_MM = 300.0     # corrección máx. aceptada (la de orillas50 era ~300)
DIGITAL_MAP_LINE_FIX_MAD_MM = 60.0      # dispersión máx. entre puntos de la cinta
ROUTE_LAP1_OPEN = False   # vuelta 1: sin asiento sin ver a < ROUTE_SLOWDOWN_MM adelante, sin el tope ROUTE_LAP1_PWM
# Vuelta 1: cerca de un asiento sin ver, en vez del escalón a ROUTE_UNSEEN_PWM dentro de
# ROUTE_SLOWDOWN_MM, rampa física: llegar a ROUTE_UNSEEN_PWM a esta distancia (mm) del asiento
# frenando con ROUTE_PROFILE_A_BRAKE_MM_S2 y latencia ROUTE_PROFILE_LATENCY_S. None = escalón.
ROUTE_UNSEEN_RAMP_MM = None
# Vuelta 1 (esquiva 12-09, opt-in): el tope sin_ver solo cuenta asientos que la cámara podría ver ya (campo
# CAMERA_HFOV_DEG, alcance ROUTE_UNSEEN_VIS_RANGE_MM, sin la isla en medio) o más cerca que v·T_LAT + v·sqrt(2·DY/A_LAT)
# a la velocidad mandada. Reales CW 1115/1117/1118: 2-3 s de tope en la recta E por asientos de S tras la esquina.
ROUTE_UNSEEN_VIS_ONLY = False
ROUTE_UNSEEN_VIS_RANGE_MM = 1300.0
ROUTE_UNSEEN_T_LAT_S = 0.30
ROUTE_UNSEEN_DY_MM = 380.0
ROUTE_UNSEEN_A_LAT = 1500.0
# Medición (seat_roi.py): registra [ROI] por asiento de frente a la cámara. Solo log.
SEAT_ROI_LOG = False
SEAT_ROI_MIN_FRAC = 0.25   # fracción mínima de píxeles de un color en la ROI para decidir color
SEAT_ROI_MAX_MM = 3500.0   # distancia máxima cámara -> asiento a medir
SEAT_COL_MARGIN_MM = 80.0  # margen de la ventana de columna (dos asientos del mismo w)
SEAT_COL_MIN_FRAC = 0.3    # fracción del área de una señal que tiene que cubrir el color en la columna
SEAT_ROI_DUMP_DIR = None   # carpeta para volcar frames con las ventanas (diagnóstico)
# Usa la clasificación por columna en la ruta (route_mode._col_gate): Empty -> asientos vacíos;
# Red/Green -> color provisional, sin frenar por esos asientos. False: sin cambio.
ROUTE_SEAT_ROI = False
SEAT_ROI_USE_MAX_MM = 1800.0   # distancia máxima a la columna para usar su clasificación
SEAT_ROI_FRAMES = 3            # frames seguidos con la misma clase (y gates) para decidir
SEAT_ROI_MAX_YAW = 1.0         # |yaw| máx del carro (grados/frame) para usar la clasificación
SEAT_ROI_MAX_BEARING = 40.0    # |rumbo| máx a la columna (grados) para usar la clasificación
# Usar también el color de la columna (provisional, sin frenar por ella). Sin la fila
# exacta la ruta se corregía tarde a toda velocidad (seeds 20/36): solo vacíos por defecto.
SEAT_ROI_COLOR = False
# Perfil de velocidad por curvatura (route_mode._profile_pwm): rápido en las
# rectas y frena antes de cada curva según su κ. False: sin cambio.
ROUTE_PROFILE = False                 # perfil de velocidad por curvatura (rectas rápidas)
ROUTE_PROFILE_BASE_PWM = 155          # piso: velocidad de curva de hoy
ROUTE_PROFILE_MAX_PWM = 255           # techo en recta
ROUTE_PROFILE_A_LAT_MM_S2 = 1500.0    # aceleración lateral máxima
ROUTE_PROFILE_A_BRAKE_MM_S2 = 600.0   # desaceleración disponible para frenar antes de una curva
ROUTE_PROFILE_LATENCY_S = 0.25        # adelanto por latencia Pi->ESP->motor
# Optional race-lap speed envelope. Distances are measured from the route centerline.
ROUTE_L23_A_LAT_LIBRE_MM_S2 = 2500.0
ROUTE_L23_LIBRE_HAZ_MM = 350.0
ROUTE_L23_PROFILE_CLEAR_A_LAT_MM_S2 = None
ROUTE_L1_PROFILE_CLEAR_A_LAT_MM_S2 = None
ROUTE_PROFILE_CLEAR_PREVIEW_MM = 400.0
ROUTE_L23_PROFILE_CLEAR_MIN_PWM = None
ROUTE_L23_PROFILE_HORIZON_MM = None
ROUTE_PROFILE_HORIZON_MM = 1500.0     # cuánto mirar hacia adelante
ROUTE_PROFILE_KAPPA_WIN = 5           # muestras (20 mm c/u, route_planner out_ds_mm) para el máximo móvil de |kappa|
# Cerca de una señal o asiento sin resolver (a menos de esto, mm) la ruta va a la velocidad base:
# el carro llega a la señal a velocidad base.
ROUTE_PROFILE_SIGN_MM = 300.0
ROUTE_PROFILE_K_MM_S_PER_PWM = 3.5    # modelo v = K*(PWM-PWM0) (twin/params.py MotorParams)
ROUTE_PROFILE_PWM0 = 25.0
# Perfil v3 (None = igual que antes). MIN_PWM: piso real del perfil; las curvas cerradas
# (sqrt(A_LAT/κ) < base) pueden bajar hasta aquí, también cerca de señales.
ROUTE_PROFILE_MIN_PWM = None
ROUTE_L23_MIN_PWM = 190    # piso del perfil en vueltas 2-3 (tc 4..11). Con el lazo sin tope en 2-3 (255 = no frenar) chocaban señales; 170 frena cerca de señales/isla. None = ROUTE_PROFILE_MIN_PWM
ROUTE_L23_HAZARD_MIN_PWM = None   # piso de zona señal/isla en vueltas 2-3 (None = ROUTE_L23_MIN_PWM)
# Tope en curvas de vueltas 2-3: {pwm, mm, radius_mm}.
# inside_exit_only limita a señales confirmadas con paso por la isla, en los primeros exit_mm de recta.
ROUTE_L23_CORNER_SIGN = None
ROUTE_CORNER_EXIT_CLEAR_MM = 70.0  # orillas170 (semilla 4) con 40 rozo E/T2R y S/T3G en v2 saliendo de esquina; twin: 0 47/48 min15mm, 40 44/48 +0.4s min27mm, 70 44/48 +0.7s; deriva de pose tras esquina ~8-14cm. reserva blanda ante señales en los primeros 500 mm de recta
ROUTE_CORNER_EXIT_INSIDE_EXTRA_MM = 0.0  # reserva adicional si se pasa del lado de la isla
ROUTE_L1_SOFT_CLEAR_MM = None  # margen blando de la ruta en vuelta 1 desde tc>=1 (con asientos sin ver). None = ROUTE_SOFT_CLEAR_MM
ROUTE_L1_MIN_PWM = None    # piso del perfil en vuelta 1 (1<=tc<4). None = ROUTE_PROFILE_MIN_PWM
ROUTE_PARK_ENTRY_PWM = 125   # tope rv al pasar el asiento de entrada al cajón (tc>=11). 12-04: real 898-905 ~280 mm/s 2.0-2.3 s
ROUTE_L1_UPLOAD_PWM = None # tope en vuelta 1 (1<=tc<4) mientras sube la ruta al ESP. None = ROUTE_UPLOAD_PWM
ROUTE_MOTOR_CURVE_LIVE = False  # Usa vb del ACK del ESP, en milivoltios.
ROUTE_MOTOR_VBAT_FILE = None  # Opcional: archivo actualizado por el medidor de la Pi, entero mV.
ROUTE_MANDO_V_255 = None     # N30 (a3647f6): mm/s del ESP a PWM 255 (LAZO_V_255). None = rv tal cual (N20)
ROUTE_MANDO_CODO_PWM = 155   # LAZO_CODO_PWM del ESP
ROUTE_MANDO_K = 3.82         # LAZO_K_FWD / LAZO_PWM0_FWD: escala con que el ESP lee el rv hasta el codo
ROUTE_MANDO_PWM0 = 45.5
ROUTE_L1_UPLOAD_LINES = None  # líneas de subida por cuadro en vuelta 1 (tc<4). None = ROUTE_UPLOAD_LINES
# Cerca de señal proporcional (estilo Regulated Pure Pursuit): a <= NEAR_MM la velocidad
# es la de MIN_PWM y sube lineal hasta la base en SIGN_MM. None: escalón a la base.
ROUTE_PROFILE_SIGN_NEAR_MM = None
# Paso muy justo a una señal (ruta a centro < NEAR_MM): rampa de MIN_PWM a TIGHT_PWM en TIGHT_MM (centro a centro). None = apagado
ROUTE_PROFILE_SIGN_TIGHT_MM = None
ROUTE_PROFILE_SIGN_TIGHT_PWM = 110
# Perfil: frenar cerca de la isla (±INNER_HALF_MM). None = apagado.
# Distancia = holgura a la caja (caras). Apagado: con 350 mm frenaba todo el carril
# interior (corrida post-f81f02ed: sin torque / frena de más).
ROUTE_PROFILE_ISLAND_MM = None
ROUTE_PROFILE_ISLAND_NEAR_MM = 150.0
# ToF del lado interior (CCW→dL, CW→dR): tope solo en roce. Umbral 20 cm tapaba el
# crucero normal (dL~15-20). Solo <12 cm (orillas219 llegó a 9).
# None = apagado. Rampa: <= NEAR_CM → ISLAND_TOF_PWM; en CM → sin este tope.
ROUTE_ISLAND_TOF_CM = 12.0
ROUTE_ISLAND_TOF_NEAR_CM = 8.0
ROUTE_ISLAND_TOF_PWM = 130
ROUTE_ISLAND_TOF_PLAN_MARGIN_MM = None  # opt-in: sin cap si 10*dL >= holgura planeada a la isla - margen (topes 12-09)
# Igual para la pared EXTERIOR (CW->dL, CCW->dR): None = apagado. 18 = WALL_PANIC_CM del ESP.
ROUTE_WALL_TOF_CM = None
ROUTE_WALL_TOF_NEAR_CM = 10.0
ROUTE_WALL_TOF_PWM = 150
ROUTE_WALL_TOF_SIGN_MM = None   # si no es None: el tope de pared solo con señal 0..N mm adelante
ROUTE_EH_SLOW_DEG = None   # opt-in: rumbo a más de N grados de la ruta (vueltas, tc 1-10) -> tope ROUTE_EH_PWM (orillas671: salió de la esquina a pw 255 con 33-55 grados de error y pegó en la pared)
ROUTE_EH_PWM = 160
DIGITAL_MAP_ROW_MEDIAN_N = 0   # opt-in: con >= N lecturas de la columna, la fila (T1/T3, T2/T4) la decide la mediana lateral, no la lectura más cercana (orillas673)
# Perfil: compensación del retraso del motor al frenar (feedforward). None = apagado.
# Si la velocidad permitida la fija una frenada por delante (no la curva donde está
# el carro), se pide v_permitida - BRAKE_FF_S * A_BRAKE (el motor sigue la rampa con
# retraso tau ~ 0.25 s) y el piso baja a ROUTE_PROFILE_BRAKE_FLOOR_PWM.
ROUTE_PROFILE_BRAKE_FF_S = None
ROUTE_PROFILE_BRAKE_FLOOR_PWM = 60
# Arranque ciego (start_fix): cada lectura de sonar pesa min(1, avance/STEP) en el
# histograma, con el avance en mm de odometría desde el frame anterior usado. Con el
# carro casi quieto el sonar repite la misma lectura y contarla N veces fijaba un δ
# falso con masa 0.97 (semilla 8: 9 lecturas iguales, δ=700 con la verdad en 290).
# None = como antes (cada frame pesa 1).
ROUTE_FIX_STEP_MM = None
# Arranque forzado: δ del cajón = mediana de lo que dice la línea naranja (recta del BEV en la columna central) si hay ≥ ROUTE_FIX_LINE_MIN lecturas; None = solo sonar
ROUTE_FIX_LINE = None
# Contrasta el avance de la cinta con un par de pilares de rectas distintas.
ROUTE_FIX_PILLAR_PAIR = False
# 3 -> 1 (2026-11-11, orillas47): con 2 votos cayó a la media del sonar, +339 con la verdad en +170 (41/42 con
# 3-4 votos: +170 y estacionó), y el ESP tomó el estacionamiento ya al lado de la madera. Gemelo (8 semillas,
# [PRUEBA]): los votos de la línea quedan a ~+40 de la verdad y entre sí a ±15; la media del sonar a 100-300.
ROUTE_FIX_LINE_MIN = 1
ROUTE_FIX_FIT_MARGIN_MM = None  # margen del voto de recta ajustada fuera del rango físico del cajón
ROUTE_FIX_FORCE_WAIT_LINE_N = 0   # >0: un arranque forzado espera N votos de línea consistentes (o azul) hasta los topes de _force_wait
ROUTE_FIX_BLUE_EARLY_N = 0   # >0: N votos azules consecutivos (span <= EARLY_SPAN_MM) fijan el arranque sin esperar DECIDE_N
ROUTE_FIX_BLUE_EARLY_SPAN_MM = 30.0
ROUTE_FIX_POST_BLUE_FEWVOTE_RNG_MM = 0.0   # >0: _post_blue con este alcance si el arranque se fijó con <=2 votos
# Fijado por masa (no forzado) solo si cuadra con la mediana de la línea naranja (si hay ≥ ROUTE_FIX_LINE_MIN lecturas): |δ − mediana| ≤ esto; None = sin chequeo
ROUTE_FIX_LINE_TOL_MM = None
# La cinta solo decide si los ToF no la contradicen: con >= ROUTE_FIX_LINE_TOF_MIN_INFORM lecturas informativas,
# el histograma en su δ (±ROUTE_FIX_WIN_MM) no puede estar más de esto (log) bajo su máximo; si no, sigue leyendo
# y al final de la recta va el pico de los ToF. None = apagado. Corridas 100/101 (2026-11-20): cinta -565, ToF ~-150 -> isla.
ROUTE_FIX_LINE_TOF_LR = None
ROUTE_FIX_LINE_TOF_MIN_INFORM = 3
# Holgura (mm) del δ de un voto de la cinta más allá del rango del cajón; fuera de eso se busca otra esquina.
ROUTE_FIX_LINE_RANGE_MARGIN_MM = 150.0
ROUTE_FIX_LINE_MIN_NA = 0.3  # |n·a| mínimo de la naranja en el voto por recta; 0.7 = solo cinta que cruza de frente (CCW decide la azul)
ROUTE_PARK_OBS_PRIOR = False  # Corrige pka al cierre de carrera si las observaciones lo contradicen.
ROUTE_PARK_REFINE = False  # Solo Pi: refina pka con las dos maderas vistas por el ToF exterior.
ROUTE_PARK_GEOM_EXT = 0  # Pi+ESP opt-in (g_geom): manda pge=1 para que el ESP, si iba a hacer la U, se pegue a la pared exterior pasado el cajon y lo busque en reversa con el sonar. 0 apagado, 1 solo con senal de entrada verde.
ROUTE_PARK_GEOM_TC = 12  # pge solo desde esta cuenta de esquinas (no cambia la linea al ESP en las vueltas 1-3)
ROUTE_PARK_GEOM_PGE_BEFORE_MM = 600  # pge desde along>=pka-esto (0 = solo tras pka; s16 early)
ROUTE_PARK_FAR_SIGNAL = 0  # Pi: manda pgf= (along de senal en salida lejana del cajon) para limitar el plan tras U
# Voto de la línea: la imagen es más vieja que la pose del ACK; se usa la pose de N frames atrás (gemelo: N=5 quita el sesgo ∝ velocidad del δ).
ROUTE_FIX_LINE_LAG_FRAMES = 0   # 2026-11-21 (orillas129): la imagen del voto es la del MISMO frame que la pose; el "lag 14" medido salía de que en el _bev.bin el frame del voto m es el 6+m+16, no 6+m (centroide del carro reproducido a 0.5 mm con +16). Con 0: 129 -> -5 mm
# Voto del cajón con la cinta azul (route_mode._blue_vote). En CCW es la que cruza el carril.
ROUTE_FIX_BLUE = True
ROUTE_FIX_BLUE_WAIT = False  # CCW: al final supuesto de la recta espera ROUTE_FIX_FORCE_WAIT_MM a la azul aunque no se vea la naranja
# Cajón = pose ubicada por la cinta + esto (la odometría de la salida se pasa siempre igual; la pose sí se corre con el δ completo).
ROUTE_FIX_POSE_MARGIN_MM = None   # el δ de la pose puede salir esto del rango del cajón (None = recortado igual que el cajón)
# Cinta azul vista DESPUÉS de fijar el arranque (aún tc=0): la mediana de N votos seguidos corrige la pose
# (no el cajón). 2026-11-23: run 185 decidió 14 frames antes de ver la cinta -> ToF δ −46 al revés,
# la isla corrigió +203 mm en la esquina 1. 0/None = apagado.
ROUTE_FIX_POST_BLUE_N = 3
ROUTE_FIX_POST_BLUE_SPAN_MM = 40.0   # rango máximo entre esos N votos (60 -> 40: 818 aplicó +57 con votos +90/+57/+32 y el carro giró la esquina 1 ~7 cm antes y le pegó a la isla; las otras 10 corridas con voto tienen rango 13-31)
ROUTE_FIX_POST_BLUE_MAX_MM = 250.0   # resto mayor que esto = otra cinta / falso: no se aplica
ROUTE_FIX_POST_BLUE_MIN_MM = 15.0    # resto menor: no vale la pena mover la pose
# Tope en CW (None = MAX_MM). Ahí la azul va oblicua (|n·a| 0.5): 1 cm de error lateral o de rumbo = 1.7 cm de voto.
# Real 945-969 CW con arranque bien votado (+598..+678): la azul votó -129..+73; 966/967 (-120/-129) chocaron con la pared N
# y 965 (-51) pasó a 58 mm de ella. Sin la azul (948/951/953/954/968) la isla en N corrige y +26..+56, parejo.
ROUTE_FIX_POST_BLUE_CW_MAX_MM = None
ROUTE_FIX_PARK_ADJ_MM = {"CW": 0.0, "CCW": -86.0}   # 2026-11-21: CCW 126/128/131 medido +83/+88/+86; CW 121/130 −2/−29
ROUTE_FIX_BLUE_HSV = ((95, 70, 60), (115, 255, 200))
ROUTE_FIX_BLUE_MIN_AREA = 150
ROUTE_FIX_BLUE_MIN_PIX = 80
ROUTE_FIX_BLUE_FAR_MM = 700.0
# Localizer: una lectura de distancia que salta más que esto respecto a la anterior del mismo sensor se ignora (eco de transición señal->pared, semilla 32); None = apagado.
LOC_SENSOR_JUMP_MM = 100.0
# Reanclaje del localizador: si un mismo ToF da LOC_REANCHOR_N lecturas seguidas fuera del gate de 3σ,
# todas del mismo signo y con dispersión ≤ LOC_REANCHOR_SPREAD_MM, se abre la P (± LOC_REANCHOR_P_MM)
# y se acepta. Para el cajón mal fijado (pose ~40 cm corrida a lo largo que el gate nunca dejaba corregir). None = apagado.
# Apagado: en el gemelo rescata cajones malos (s14 de 0 a 12 giros) pero con cajón bueno reancla contra señales
# sin mapear y lecturas en el tope de 500 mm (12 giros 12/16 -> 9/16). Falta: solo tras fijar el cajón y solo a lo largo.
LOC_REANCHOR_N = None
LOC_REANCHOR_SPREAD_MM = 40.0
LOC_REANCHOR_P_MM = 400.0
# tL/tR fuera del gate de 3σ que repite el mismo nu (± SPREAD) a lo largo de esto (mm de avance, en recta, tc>=1): reancla. None = apagado.
LOC_REANCHOR_LAT_TRAVEL_MM = None
# Perfil: aceleración lateral menor en curvas muy cerradas (|κ| > TIGHT_KAPPA, 1/mm).
# Con radio < lookahead (200 mm) el pure pursuit corta hacia adentro (esquinas de la
# isla, semilla 3). None = apagado (todas las curvas con A_LAT_MM_S2).
ROUTE_PROFILE_TIGHT_KAPPA = None
ROUTE_PROFILE_A_LAT_TIGHT_MM_S2 = 1500.0
# Freno por urgencia al salirse de la ruta. None = apagado (solo ROUTE_CTE_PWM).
# Con |cte| > ROUTE_CTE_SLOW_MM se proyecta la ruta de adelante (ROUTE_CTE_HORIZON_MM)
# corrida el mismo cte: si en algún punto queda a menos de URGENT_MM de la isla, una
# señal posible o la pared, y más cerca que la ruta misma, el tope es URGENT_PWM.
# Si no hay peligro, el tope es ROUTE_CTE_PWM (poner 255 para no frenar).
ROUTE_CTE_URGENT_MM = None
ROUTE_CTE_URGENT_PWM = 120
# Arranque ciego: un pico a menos de esto (mm) del extremo del rango de δ, sin votos de la línea, no fija el avance. None = apagado.
ROUTE_FIX_EDGE_MM = None
ROUTE_CTE_HORIZON_MM = 600.0
# Subida de ruta: con ROUTE_UPLOAD_SLOW se frena mientras la ruta nueva sube al ESP (el ESP
# sigue la anterior). Con DIFF_MM se frena solo si la ruta nueva se aparta más de DIFF_MM de la
# que tiene el ESP en los próximos HORIZON_MM delante del carro. None: siempre (como antes).
ROUTE_UPLOAD_DIFF_MM = None
ROUTE_UPLOAD_STEP_MM = 40.0   # separación de puntos de la ruta subida al ESP (más = menos líneas RTP = subida más corta)
ROUTE_UPLOAD_LINES = 1        # líneas de subida de ruta por frame (>1 necesita baud > 115200 en Pi y ESP)
ROUTE_UPLOAD_HORIZON_MM = 700.0
ROUTE_UPLOAD_RAMP_PWM = None  # tope de subida: baja a lo más esto por cuadro desde el último mando (sin frenón); None = de golpe
# Holguras y pesos del planificador (ring_route.RouteParams); los valores son los de por defecto.
ROUTE_HARD_CLEAR_MM = 55.0   # holgura mínima de la huella (duro), RouteParams.hard_clear_mm
ROUTE_SOFT_CLEAR_MM = 140.0  # debajo de esto se castiga, RouteParams.soft_clear_mm
ROUTE_W_CLEAR = 8.0          # RouteParams.w_clear
ROUTE_L0_CTE_PWM = None  # tope de PWM en tc=0 con el cajón ya ubicado y |cte| > ROUTE_L0_CTE_MM (None = sin tope)
ROUTE_L0_CTE_MM = 40.0
ROUTE_L23_LEFT_K_TC_MAX = 12  # el factor propio solo rige con tc < esto
ROUTE_L23_LEFT_K_FACTOR = None  # vueltas 2-3: factor de κ a la izquierda propio (None = ROUTE_PROFILE_LEFT_K_FACTOR)
# El planificador minimiza tiempo con el modelo del perfil, no largo + curvatura. False: sin cambio.
# ACCEPT VMIN230: TIME_COST+PLAN_VMIN=230 (cen96 96/96 vs tip 93/96). BRAKE trapecio sigue OFF/no en tip.
ROUTE_TIME_COST = True
ROUTE_PLAN_VMIN_PWM = 230  # piso de velocidad del costo de tiempo de la DP (None = ROUTE_PROFILE_BASE_PWM)

# Carro real: planear en un hilo aparte (la DP tarda ~1-2 s en la Pi 5).
# El twin lo deja en False para que cada corrida sea reproducible.
ROUTE_PLAN_ASYNC = False
# Llena las cachés de la DP al crear RouteMode (antes de armar), ambas direcciones. False: sin cambio.
ROUTE_WARM = False
# Twin: retraso (s) entre que se pide un plan y que se adopta, como la DP en la Pi 5 (~1 s).
# Se cuenta en frames de la Pi (PI_FPS). None: al instante (como antes). Solo sin ROUTE_PLAN_ASYNC.
ROUTE_PLAN_DELAY_S = None
# Tope de PWM mientras hay un plan en curso (hilo de ROUTE_PLAN_ASYNC o ROUTE_PLAN_DELAY_S):
# la ruta vieja puede pasar por la señal recién vista. None = sin tope.
ROUTE_PENDING_PWM = None
# Estaciones (~75 mm c/u) delante del carro que una replaneación deja iguales.
ROUTE_LOCK_STATIONS = 7
# Segundos que el prefijo fijo se adelanta (a la velocidad del tope actual) por lo que tarda el plan. None = desde el carro.
ROUTE_LOCK_LEAD_S = None
# Tras subir una ruta nueva al ESP (RTE): tope de PWM durante ROUTE_SWAP_FRAMES frames. None = sin tope.
ROUTE_SWAP_PWM = None
ROUTE_SWAP_FRAMES = 0
ROUTE_SWAP_NEW_ONLY = False  # True: el tope solo si esa ruta incorporó una señal nueva (o cambió de color)
ROUTE_SWAP_DIFF_MM = None   # None: siempre; mm: solo si la ruta nueva se aparta tanto de la del ESP (horizonte ROUTE_UPLOAD_HORIZON_MM)
# Mientras sube una ruta nueva al ESP (RTB/RTP/RTE) se baja a ROUTE_SLOW_PWM.
# False: no se baja (el ESP sigue la anterior hasta el RTE); el ALTO (cap 0) se queda.
ROUTE_UPLOAD_SLOW = True
# Mientras sube una ruta que cambia (ver ROUTE_UPLOAD_DIFF_MM), el ESP gira con el obs de la Pi
# (ruta nueva) en vez de su ruta vieja (ps=1 en el V2) y no se aplica ROUTE_UPLOAD_PWM. False: sin cambio.
ROUTE_UPLOAD_PI_STEER = True   # 11-27 orillas408: el ESP siguió 0.7 s la ruta vieja sin el rojo E/T2 (subidas cortadas por replanes); banco 384: 34 vs 36 fallas, −0.32 s
# Con ps=1, además de la rueda (pw=), puntos de la ruta nueva adelante del carro (pq=x;y;x;y..., marco de la ruta
# activa del ESP): el ESP hace su pure pursuit hacia ellos con SU pose (sin el retraso de la Pi) y su predicción
# RUTA_LAG_S. orillas832-834 (12-03, CW, esquina NW de la isla): la rueda pw= llega ~100 ms tarde (pose de la Pi ~36 ms
# detrás del ESP + cuadro + UART) y sin predicción; con el carro girando a ~95°/s la Pi seguía pidiendo +13..15° a la
# derecha cuando el ESP ya pedía -18°: 832 bajó a -38° y pegó en la isla, 834 pasó a 72 mm, 833 (pw 4-6°) a 126 mm.
# Lista de distancias a lo largo de la ruta desde el punto más cercano de la Pi (mm); vacía = solo pw=.
ROUTE_UPLOAD_PI_POINTS_MM = ()
# Error lateral (mm, odometría) arriba del cual se baja a ROUTE_SLOW_PWM.
ROUTE_CTE_SLOW_MM = 40.0
# Frames máximos detenido esperando ver un asiento (luego sigue lento).
ROUTE_STOP_MAX_FRAMES = 80
# Votos de color con los que un asiento sin confirmar ya cuenta como señal provisional.
ROUTE_PROVISIONAL_VOTES = 2
ROUTE_FIX_BLUE_AHEAD_ONLY = False  # arranque: voto de cinta azul cuyo centro queda atrás del carro (en el sentido de la vuelta) se ignora (orillas686/687)
ROUTE_PROV1_AHEAD_MM = None  # vuelta 1 (tc<4): 1 voto de un color y 0 del otro, recta actual o siguiente, a < esto adelante = provisional (orillas680)
ROUTE_PROV1_HOLD_FRAMES = 5  # ...y ese voto sigue solo al menos estos cuadros (el 2o voto normal llega al cuadro siguiente)
ROUTE_FIX_RECTA_MAX_DEG = 35.0   # voto 'recta' del arranque solo con el carro a <= esto de la recta (None = siempre)
# Desde esta cuenta de esquinas los asientos sin ver ya no bajan la velocidad (la ruta los esquiva
# igual). orillas48: N/T3 sin confirmar hasta la vuelta 3 y PWM 130 en cada pasada. None = siempre frenan.
ROUTE_UNSEEN_MAX_TC = 4
# DigitalMap: confirma un asiento con >= VOTES votos de un color, la detección más cercana a <= DIST_MM
# del asiento y LEAD votos más que el otro color.
DIGITAL_MAP_CONFIRM_VOTES = 3
DIGITAL_MAP_CONFIRM_DIST_MM = 160.0
DIGITAL_MAP_CONFIRM_LEAD = 2
DIGITAL_MAP_NEXT_ROW_WEAK_DEG = 60.0  # recta siguiente vista casi de frente: vota sin confirmar fila (orillas399-401)
DIGITAL_MAP_WEAK_NEAR_MM = 0.0        # voto débil de la recta siguiente con rayo cámara->pie <= esto y sin girar sí confirma (0 = off)
DIGITAL_MAP_VOTE_LOG = False   # [DMAP] voto: cada voto a un asiento que todavía no está confirmado con ese color (va a la telemetría)
DIGITAL_MAP_RECHECK_COLOR = False  # exigir evidencia cercana y unívoca para rectificar un asiento
DIGITAL_MAP_ROW_MOVE_FRAMES = 10  # observaciones cercanas para cambiar de fila un asiento confirmado (0 = inmediato)
DIGITAL_MAP_ROW_MOVE_NEXT = False   # True: también cambia de fila latas confirmadas de la recta siguiente (orillas976)
DIGITAL_MAP_ROW_MEDIAN_MAX_MM = None   # mm de rayo: la mediana de fila (ROW_MEDIAN_N) solo con lecturas a <= esto; None = todas
DIGITAL_MAP_ROW_UNSURE_BOTH = False   # True: confirmada/provisional sin ROW_MEDIAN_N lecturas a <= ROW_MEDIAN_MAX_MM -> row_candidates da las dos filas (fantasmas de ROUTE_CONF_GHOST_TC y ROUTE_HALF_SEEN) (orillas987/988)
DIGITAL_MAP_X_RESEAT = False   # X soltada por una T de otro color: recolocarla en la columna opuesta (orillas441/537/545)
# Lata vista de cerca (rayo <= DIGITAL_MAP_CARD_CONFLICT_RAY_MM), de frente y sin girar, a <=160 mm de un asiento que la
# carta no deja por otro confirmado de la recta: tras N vistas se suelta el confirmado (orillas833: E/T3 confirmada de
# lejos, la lata real en E/X1). 0 = apagado.
DIGITAL_MAP_CARD_CONFLICT_N = 0
DIGITAL_MAP_CARD_CONFLICT_RAY_MM = 900.0
# Arranque ciego (start_fix.py): el cajón puede estar en cualquier punto de la
# recta de salida (pegado a la pared exterior). Se arranca suponiéndolo lo más
# atrás posible y el avance se fija con los sonares (pared del fondo a ≤119 cm).
# Lo que ve la cámara antes se guarda y se vota ya con la pose corregida.
ROUTE_START_BLIND = True
ROUTE_FIX_MAX_YAW_RATE_DPS = None  # °/s del yaw del ACK; None conserva el límite por lectura
# Convergencia: masa del histograma en ±ROUTE_FIX_WIN_MM y lecturas informativas mínimas.
ROUTE_FIX_MASS = 0.97
ROUTE_FIX_WIN_MM = 20.0
ROUTE_FIX_MIN_INFORM = 4
ROUTE_FIX_STABLE_INFORM = None  # fija sin línea si el pico no se movió (±WIN, masa >= ROUTE_FIX_STABLE_MASS) en N lecturas informativas
ROUTE_FIX_STABLE_MASS = 0.75
ROUTE_FIX_EARLY_STABLE_TOF = False  # permite fijar antes de ver la pared si el pico convergió y se mantuvo

# 2026-08-28: Excepción "interior pass". Cuando el obstáculo se esquiva hacia
# el mismo lado que la pista va a girar, la Pi mandaba intr=1 y el ESP32 dejaba
# de bloquear detectarEsquina() por ese obstáculo. Rompió la garantía dura
# "veo obstáculo -> no giro": el TurnDirectionTracker fijó "L" MAL (el rojo del
# arranque se clasificó "beyond"), eso puso intr=1 para todo verde, y el ESP32
# giró en pleno latiguazo ladeado a +37deg -> falsa esquina -> choque.
# False = intr SIEMPRE 0 = garantía dura restaurada. Volver a True solo cuando
# el turn-dir esté confiable Y el ESP32 tenga el gate de alineación.
INTERIOR_PASS_ENABLED = False

# ─── Obstáculo EXTERIOR pegado a la boca de la esquina ───────────────────────
# Caso (reporte del usuario, HUD orillas424): la pista va a girar (naranja
# cerca) y justo en la boca de la esquina hay un cono cuyo lado de paso WRO es
# el CONTRARIO al giro -> verde con giro a la DERECHA, o rojo con giro a la
# IZQUIERDA (o sea, NOT is_interior_pass). Ahí no se puede girar todavía: hay
# que pasar el cono COMPLETO por el lado correcto (el exterior del giro), yendo
# recto, y solo cuando ya quedó atrás soltar el giro.
#
# Sin esto, classify_and_split() lo manda a "beyond" (está al otro lado de la
# naranja) -> desaparece del plan -> prio=0/mem=0 -> el ESP32 ve vía libre y
# gira CONTRA el cono.
#
# Fix (solo Pi, NO toca PurePursuit.ino): mientras se cumpla el caso, ese cono
# se RESCATA de "beyond" y se trata como "mío":
#   (a) sigue en bev_obstacles -> la centerline lo esquiva por el lado WRO
#       correcto (_clamp_to_pass_side: verde->izquierda, rojo->derecha),
#   (b) prio=1/mem>0 -> el ESP32 mantiene bloqueado detectarEsquina().
# Cuando el cono cruza el eje, _prune lo tira; como la naranja está cerca,
# RECUP_SUPPRESS_NEAR_ORANGE_Y ya anula el pulso `pasado` -> el ESP32 pasa
# directo a GIRANDO. NO es el intento viejo de "interior pass" (ese soltaba el
# giro ANTES via intr=1; esto lo RETIENE). No se toca intr ni el .ino.
# 2026-09-01 (rama SectionTurning): OFF. En el modelo por-tramos todo lo que
# está pasando la naranja es "beyond" y se maneja cuando ya estás en esa recta
# (tras la maniobra). No se rescata ningún cono exterior -> rescue_fn=None,
# _ext_corner_hold nunca se activa, y toda la lógica CORNER_EXT_PASS_* queda
# inerte.
CORNER_EXTERIOR_PASS_ENABLED = False

# Dirección de giro de la pista para ESTE campeonato. El equipo la sabe al
# montar la pista. Si se fija ("L" o "R"), se usa para decidir interior/exterior
# en vez de la que infiere TurnDirectionTracker por visión — que en el intento
# viejo de interior-pass se fijó MAL (rojo de arranque mal clasificado) y causó
# el choque. None = usar el tracker de visión (comportamiento de siempre).
CORNER_TURN_DIR_OVERRIDE = None   # None | "L" | "R"

# El cono cuenta como "en la boca de la esquina" si la naranja está a near_y
# >= esto. 2026-08-31: era RECUP_SUPPRESS_NEAR_ORANGE_Y (285) y en los frames
# del usuario el verde se escapaba a "beyond" a near_y~281 (antes de llegar a
# 285) -> se dejaba de esquivar a media aproximación -> reaparecía como
# fantasma. 230 lo agarra apenas la naranja se ve estable, con pista por
# delante, y no se suelta.
CORNER_EXT_PASS_NEAR_ORANGE_Y = 230.0

# ...y solo si el cono no está más de esto ADELANTE de la línea naranja (px
# BEV; y decrece hacia adelante -> "no más allá de BAND" = oy >= near_y - BAND).
# Un cono ya metido en la recta siguiente NO se rescata: lo resuelve esa recta
# después de girar. Subir si el cono de esquina se ve más lejos de la línea.
CORNER_EXT_PASS_BAND_PX = 70.0

# Cap de |steer_deg| mientras se rescata el cono exterior. 2026-08-31: era 12
# ("ir vertical"); el usuario pidió que ESQUIVE de verdad (como un cono
# normal) porque ir recto lo rozaba. 25 deja arquear lo que pida la centerline
# sin dar un volantazo. 0 = sin cap.
CORNER_EXT_PASS_MAX_STEER_DEG = 25.0

# Tras rescatar un cono exterior, cuántos frames más se mantiene prio=1 (giro
# BLOQUEADO) DESPUÉS de que el cono desaparece de memoria. Arregla lo de los
# frames del usuario: el fantasma del verde se poda como "PASADO" por arrastre
# (y>345) cuando el carro NO lo pasó de verdad -> GIRANDO entraba y barría
# hacia el cono. Con esto el giro no se suelta hasta ~10 frames (~0.7s ~=
# 240mm de avance) después de que el cono se fue = genuinamente atrás.
CORNER_EXT_PASS_TURN_BLOCK_FRAMES = 10

# ─── PID de fallback (igual que wro_runtime.py) ───────────────────────────────
RED_TARGET_PX    = 140
GREEN_TARGET_PX  = 500
PID_KP           = 1.000
PID_KD           = 0.33
CORR_LIMIT_PX    = 160.0

# ─── Cámara / captura ─────────────────────────────────────────────────────────
CAM_INDEX      = 1
SERIAL_PORT    = "/dev/ttyS0"
BAUDRATE       = 115200  # = PI_BAUD del ESP; 921600 rinde ~1.8 s/ronda en el twin
# "*HH" (XOR) al final de cada línea Pi->ESP; el ESP (checaLineaPi) tira las dañadas. En
# pista, con el motor en carga, el UART perdía/cambiaba bytes (carro v2, 2026-11-09).
# Requiere PurePursuit.ino con checaLineaPi; un ESP viejo tomaría "*HH" como parte del valor.
UART_CHECKSUM  = True
# Reenvío de la ruta: si N frames después del RTE el ACK no trae rn = puntos subidos, se
# vuelve a mandar completa (una línea perdida dejaba al ESP con la ruta vieja).
ROUTE_UPLOAD_RETRY_FRAMES = 10
# Procesar 1 de cada N lecturas del grabber. Era 3: con el grabber devolviendo el último frame sin
# esperar, 2 de 3 eran repetidos y daba igual. Desde que read() espera un frame nuevo (2026-11-11)
# con 3 el loop bajaba a 40/3 = 13 Hz -> 1 = cada frame nuevo de la cámara (40 fps).
PROCESS_EVERY  = 1
WARMUP_FRAMES  = 40      # frames descartados para estabilizar exposición

# ── Chequeo de cámara antes de dar LISTO (2026-09-14) ──────────────────────────
# orillas940: la cámara arrancó mandando frames NEGROS y a los 5 s del GO libcamera
# dio "Camera frontend has timed out"; el runtime siguió procesando el último frame
# (ThreadedFrameGrabber.read() lo repite para siempre) con el LED de LISTO encendido.
# Ahora el LED NO se prende hasta ver CAM_CHECK_FRAMES frames NUEVOS con imagen real
# en CAM_CHECK_TIMEOUT_S; si falla, se cierra y reabre la cámara y se reintenta
# (indefinidamente, LED apagado). Mientras espera el botón (desarmado) se sigue
# vigilando: sin frames nuevos por CAM_STALE_S o CAM_BLACK_FRAMES negros seguidos ->
# LED apagado, se cancela un botón pendiente y se repite el chequeo. Ya ARMADO no se
# toca nada (reabrir a media ronda queda pendiente).
CAM_CHECK_ENABLED   = True
# Modo demo (demo.py): acomodo conocido "W/T1:R,N/X2:G,..." (marco del mapa, cajón en W) y cámara ignorada.
# None = carrera normal. En la Pi se enciende con DEMO_FILE (primera línea = acomodo).
DEMO_LAYOUT = None
DEMO_FILE = "~/wro_demo"
CAM_CHECK_FRAMES    = 15     # frames nuevos con imagen real para aprobar
CAM_CHECK_TIMEOUT_S = 3.0    # tiempo máximo por intento
CAM_CHECK_P99_MIN   = 60     # percentil 99 de luminancia por debajo = frame negro
CAM_STALE_S         = 1.0    # desarmado: sin frame nuevo por esto -> cámara caída
CAM_BLACK_FRAMES    = 15     # desarmado: frames negros seguidos -> cámara caída
CAM_REOPEN_WAIT_S   = 4.0    # espera tras soltar la cámara antes de reabrir (igual que stop + sleep 4 + start)
CAM_REOPEN_JOIN_S   = 35.0   # espera a que el hilo salga de un cap.read() colgado (~30 s); si no, el
                             # proceso sale con código 3 y systemd (Restart=always) lo relanza

# ─── Aviso de esquina al ESP32 (es= en el V2) — solo lo usa GIRO_RAPIDO ──────
# La naranja vista hace poco = la esquina existe aunque un cono de la recta que
# sigue tape el sonar del lado del giro. El momento del giro lo sigue poniendo
# el frontal del ESP (ventana GR_FRONT_CM). En horario la naranja pasa bajo el
# carro ~35 cm antes del disparo; en antihorario sigue enfrente al disparar.
CORNER_HINT_TO_ESP = False   # False: el V2 sale igual que siempre
CORNER_HINT_NEAR_Y = 120.0   # px BEV: naranja a menos de ~520 mm del eje delantero
CORNER_HINT_HOLD_S = 1.5

# ─── Mapa de pista (track_map / map_view) — runtime_nuevo.py ─────────────────
# SHADOW: odometría + localizer + SignMap + log [MAP] + panel HUD; sin tocar V2 ni control.
# ENABLED: además inyecta señales en BEV, gr/gf al V2, opc. classify/pasado.
TRACK_MAP_SHADOW = True
TRACK_MAP_ENABLED = False
MAP_VIEW_IN_HUD = True
TRACK_MAP_CLASSIFY = False
TRACK_MAP_PASADO = False
GR_PI_LAP1 = 0
GR_GF_DEFAULT_CM = 50
GR_GF_INNER_CM = 60
GR_GF_OUTER_CM = 35
# Centro del cajón en coords app (w); x_campo sur ≈ 1500 - w
PARK_LOT_CENTER_W_MM = 1177.0
MAP_OBS_DEDUP_PX = 60.0
MAP_YAW_RATE_SKIP_DEG_S = 120.0
MAP_LOG_COST_EVERY_N = 60

# Regla sorpresa WRO, 9 noviembre 2026. Activar solo en el intento declarado.
SURPRISE_RULE = False
SURPRISE_RED_FOREGROUND = False  # separa el rojo de primer plano dentro de un contorno mixto
SURPRISE_GREEN_FOREGROUND = False  # separa el verde de enfrente cuando el contorno lo une con otro verde de atrás (orillas540 E/T1)
SURPRISE_GREEN_CORE_TOP = False   # verde leído alto (>=125): cima recortada al verde puro; la pared negra lo inflaba a 150 (orillas551)
SURPRISE_GREEN_CORE_BOX = False   # caja del verde = bloque de verde puro que llega al pie; la pared negra entra en la máscara Green y unía la lata con la pared y lo de encima (orillas827: normal 153 -> 150 falso, chico 76-85 nunca declarado)
SURPRISE_RED_CORE_TOP = False     # rojo leído > 108: cima recortada al rojo puro si así queda normal; el fondo guinda tras el muro lo inflaba a 150 (orillas1035/1036 S/T1)
SURPRISE_EDGE_TRACK_MM = 0.0  # opt-in: compuerta de asociación de tracks abierta (mm, máximo); 0 = 140 mm fijos (orillas442)
SURPRISE_EDGE_TRACK_EDGE_ONLY = False  # True: solo en orilla o sin piso (pierde el W/T2 de orillas442); False: también con piso si hay racha del mismo seat
SURPRISE_EDGE_TRACK_BAND_MM = 10.0  # la compuerta abierta solo acepta alturas de 50 ±10 mm (orillas439: 37 y 83 mm en verde E/T2)
SURPRISE_EDGE_TRACK_SLACK_MM = 100.0
SURPRISE_NORMAL_MEM3 = False  # opt-in: la memoria de asiento en 100 exige 3 votos (no 1) (orillas452)
SURPRISE_CLIP_NO_NORMAL_MEM = False  # ver la línea siguiente
SURPRISE_MAGENTA_TOP_TRIM = False  # opt-in: recorta el magenta de arriba de un rojo leído como normal y lo mide otra vez (orillas458-459)  # opt-in: un 100 cortado en la orilla o sin piso no fija la memoria del seat (orillas452-454)  # holgura sobre lo que se movió el carro; con 200 mm el W/T2 de 442 sube, pero también W/T1 falsos (cuadros 82 y 152)
SURPRISE_SIN_PISO_TOL = 0  # cuadros seguidos sin piso que no borran la racha de votos (0 = como antes; orillas442)
SURPRISE_RED_NOT_MAGENTA = False  # descarta rojos que son magenta oscuro (pared del cajón) antes de medir la sorpresa
SURPRISE_HEIGHT_TOL_MM = 18.0
SURPRISE_SMALL_MAX_MM = None   # tope de altura del 50 (None = solo la tolerancia); orillas1020: normal sin cima a 61-68
SURPRISE_RED_Z_GAIN = None   # [(pie mm, ganancia)]: el rojo se mide bajo con la distancia (orillas743-749); interp, constante fuera
SURPRISE_CONFIRM_FRAMES = 3
SURPRISE_FIRST_SIGN_NORMAL = True   # la primera señal no puede ser especial (regla): la 1a lata del tramo del cajón vista antes de la 1a esquina (su columna) se publica normal aunque no se mida su altura (orillas1030)
SURPRISE_EDGE_PX = 48   # px: sin señal especial (50/150) tan cerca de la orilla del cuadro (orillas413: rojo a x=8 midió 61 mm)
SURPRISE_SPECIAL_MAX_MM = 1000.0   # mm del pie: más lejos la altura sale baja (orillas425: normales a 1.3 m = 40-58 mm; orillas429/430: verde normal a 540-590 mm midió 48-57 y se declaró 50). A <=300 mm el normal mide >=68 y el chico real 50-62 (orillas424-428)
SURPRISE_APPROACH_MM = 0.0   # mm que debe acercarse la racha de votos antes de declarar 50/150 (orillas429/430: normal a 590 mm mide ~55)
SURPRISE_START_MAX_MM = 400.0   # tope de pie mientras el arranque no está fijado (RouteMode.fixed False): los falsos de orillas429/430 (verde normal a 540-590 mm) fueron aquí
SURPRISE_TALL_MAX_MM = 1500.0   # tope de pie del 150: la altura lejana solo sale BAJA (nunca alta), así que un 150 no es falso positivo; el gemelo lo mide bien a 1300 mm
SURPRISE_FAR_NORMAL_MAX_MM = 0.0   # opt-in: pie más lejos que SPECIAL_MAX con altura entre 100-tol y esto = normal (orillas575: lejos el normal mide 110-143; 653/656: 96-125); 0 = apagado
SURPRISE_FAR_TRACK_FRAC = 0.0   # opt-in: normal lejano: la compuerta de track crece a esta fracción del pie (orillas653: a 1.2-1.6 m el pie brinca 150-370 mm entre cuadros y la racha de 3 no se juntaba); 0 = 140 fijos
VISION_SMALL_FAR_NORMAL = False   # opt-in (con SURPRISE_FAR_NORMAL_MAX_MM): blob < 1000 px con pie > SPECIAL_MAX y altura de normal también pasa (orillas656: el verde de E/T3 a 1.3-1.6 m, 96-116 mm, se tiraba por chico 0.5 s)
SURPRISE_LOG_WAIT = False   # [SURPRISE] espera: lata vista a <= 2.2 m que el intérprete todavía no suelta, con altura y votos
SURPRISE_DEFER_AMBIGUOUS_TALL = False
SURPRISE_GREEN_TALL_MIN_MM = 0.0   # verde leído alto bajo esto no es 150 (946-953: normales verdes 126-139; altas reales 141-163); 0 = apagado
SURPRISE_Z_MAX_MM = 180.0   # estimate_height: arriba de esto = caja mala (None)
SURPRISE_RED_TALL_MIN_MM = 0.0   # rojo medido >= esto = 150, también arriba de Z tol (948-954: normales <=131, el 150 142-180+); 0 = apagado
SURPRISE_RED_TALL_MAX_MM = None   # pie máximo de ese 150 rojo; None = SURPRISE_TALL_MAX_MM
SURPRISE_TALL_NEAR_MM = 800.0   # pie: más cerca, una lata leída 125-150 es la de 150 (cima subestimada de cerca, orillas604); más lejos ±tolerancia
SURPRISE_TALL_NEAR_MIN_MM = None   # pie <= TALL_NEAR_MM: altura >= esto = 150 (None = corte 125 por clase más cercana)
SURPRISE_CLEAN_SPECIAL_EARLY = False   # confirma especiales cercanos con una racha limpia, aunque el pie se aleje
SURPRISE_START_APPROACH_MM = 0.0   # acercamiento exigido en el arranque
SURPRISE_SIDE_CLIP_SMALL = False   # opt-in: caja cortada solo de lado (cima y pie enteros) que mide 50 cuenta como chico y publica su pie (orillas558/561/562)
SURPRISE_SMALL_HW_MAX = 1.3   # alto/ancho del bbox: el chico (50) ~0.8-1.1 en la orilla y de frente; el normal (100) >=1.4
SURPRISE_MIN_CONTOUR_AREA = 200.0  # la señal de 50 mm debe verse antes que el corte normal de 1000 px

# Opcional: altura esperada de un bloque NORMAL de 100 mm según su pie en BEV.
# Pares (distancia longitudinal desde el origen BEV, mm; alto del bbox, px),
# ordenados. Vacío: geometría H + montaje de cámara. Nunca extrapola la tabla.
SURPRISE_NORMAL_HEIGHT_SAMPLES = ()
# Vueltas 2-3 (tc 4..11): frenado/agarre del perfil propios. None = los de ROUTE_PROFILE_*.
ROUTE_L23_A_BRAKE_MM_S2 = None
ROUTE_L23_A_LAT_MM_S2 = 4000   # vueltas 2-3: aceleración lateral del perfil (la base 2767)
ROUTE_L23_K_MM_S_PER_PWM = 3.82   # vueltas 2-3: K del perfil = LAZO_K_FWD del ESP (3.82); None = el de la ruta
ROUTE_L23_SIGN_MM = 150.0         # vueltas 2-3: fin de la rampa de la señal (la base 192.5)
ROUTE_L23_SIGN_NEAR_MM = 130.0    # vueltas 2-3: a menos de esto, piso (la base 172.5)
ROUTE_L23_SIGN_MM_L3 = None      # vuelta 3 (tc 8..11): zona lenta de señal propia; 0 = sin tope de señal (None = ROUTE_L23_SIGN_MM)
ROUTE_L23_OUTER_SIGN_MM = None    # vueltas 2-3, señales de la fila exterior (X1/X2): fin de su rampa de velocidad
ROUTE_L23_OUTER_NEAR_MM = 300.0   # a menos de esto, el piso ROUTE_L23_OUTER_PWM
ROUTE_L23_OUTER_PWM = 150
ROUTE_FULL_SOFT_CLEAR_MM = 100.0   # holgura blanda del plan con el mapa completo (_prm_for)
ROUTE_FULL_W_KAPPA = None         # peso de curvatura del plan con el mapa completo (None = ROUTE_W_KAPPA)
ROUTE_FULL_W_CLEAR = 2.0          # peso de holgura del plan con el mapa completo
ROUTE_FULL_HARD_CLEAR_MM = None   # None = ROUTE_HARD_CLEAR_MM
ROUTE_FULL_SIGN_EXTRA_MM = 40.0   # mapa completo: holgura extra solo blanda contra señales (RouteParams.sign_extra_mm). orillas941 rozó S/T2G en vuelta 2 (tR 7); gemelo acomodo 938-941: mín vueltas 2-3 62 -> 82 mm; en dura (+60) el plan salía infactible
ROUTE_MAP_HEADING_LEAD_S = 0.0   # el mapa (y la sorpresa) proyectan con el rumbo + tasa de giro x esto: la pose cambia por ACK (~10 Hz) y el cuadro es más nuevo. 932-941: error angular de votos = -0.11 s x tasa (girando >80°/s: 15°); con 0.11 en giro 44% -> 62% de votos a <160 de su asiento, 936 E/X1 d 245 -> 140. 0 = apagado
ROUTE_L23_LATENCY_S = 0.06        # vueltas 2-3: adelanto del frenado del perfil (None = ROUTE_PROFILE_LATENCY_S)
# Opt-in por vuelta dentro de L23 (corte tc = ROUTE_LAP23_BRAKE_TC_MAX, default 8). None = ROUTE_L23_*.
ROUTE_LAP23_BRAKE_TC_MAX = 8
ROUTE_LAP2_L23_LATENCY_S = None   # vuelta 2, tc 4..<corte
ROUTE_LAP3_L23_LATENCY_S = None   # vuelta 3, tc corte..10
ROUTE_LAP2_L23_A_BRAKE_MM_S2 = None
ROUTE_LAP3_L23_A_BRAKE_MM_S2 = None
ROUTE_L23_CLEAR_CURVE_LEAD_REDUCTION_S = 0.0  # opt-in: acorta adelanto solo al sobre de curvatura (tc TC_MIN..TC_MAX)
ROUTE_L23_CLEAR_CURVE_LEAD_REDUCTION_EARLY_S = 0.0  # opt-in: reducción menor en tc EARLY_MIN..TC_MIN (p.ej. 0.01 + 0.02)
ROUTE_L23_CLEAR_CURVE_LEAD_TC_EARLY_MIN = 5  # inicio ventana early (exclusivo del main si EARLY_S>0)
ROUTE_L23_CLEAR_CURVE_LEAD_TC_MIN = 5
ROUTE_L23_CLEAR_CURVE_LEAD_TC_MAX = 11  # exclusivo (no tc>=11)
ROUTE_L23_CLEAR_CURVE_CLEAR_MM = 50.0   # holgura extra mínima en la huella para activar el alivio
ROUTE_L23_CLEAR_CURVE_SIGN_EXTRA_MM = 0.0  # holgura adicional exigida solo a señales (pared/isla usan CLEAR_MM)
ROUTE_L23_CLEAR_CURVE_PURSUIT_GATE = False  # gate de recta con |κ| pursuit en lugar del kmax del perfil
ROUTE_L23_CLEAR_CURVE_NO_FF = False  # no restar BRAKE_FF en el muestreo donde aplica el alivio de curva
ROUTE_L23_CLEAR_CURVE_CURVE_K_PURSUIT = False  # sobre de curvatura del alivio con κ pursuit (tc≥LAP2 cut)
ROUTE_MAP_FREEZE_PARK = True      # el congelado también cubre la recta del cajón
ROUTE_MAP_FREEZE = True           # vueltas 2-3: el mapa del planificador no pierde señales (ver route_mode)
ROUTE_X_SOLA = False              # X no confirmada fuera del plan si su recta ya tiene otra confirmada (la X va sola; orillas961/962)
ROUTE_MAP_FREEZE_TC = 0           # desde qué esquina congela (antes fijo 4); 0 = desde que ubica el cajón (orillas135/137: soltaba el rojo de S/T1 antes de la esquina 1)
ROUTE_L23_PWM0 = 45.5             # LAZO_PWM0_FWD
ROUTE_L23_MAX_PWM = None          # vueltas 2-3: techo del perfil en recta (None = ROUTE_PROFILE_MAX_PWM)
ROUTE_L23_ENTRY_PWM = None        # tope del perfil mientras tc==4 (primer tramo de la vuelta 2); None = sin tope
ROUTE_L23_ENTRY_REPLAN_FRAMES = None  # si se indica, aplica el tope solo al llegar a tc=4 con un plan reciente

# Final sin U: la ruta pega el carro a la pared del cajon (route_mode: hug). Defaults = los getattr de route_mode.
ROUTE_BARRIER_EXTRA_MM = 30.0  # margen extra (mm) de la ruta a las maderas del cajón en las vueltas (orillas364/367: al salir de la esquina rozaba la punta)
ROUTE_FINAL_BARRIER_EXTRA_MM = 0.0  # margen a las maderas en el plan final (hug); 0 = el de las vueltas (orillas404/406: rozaba la 1a madera al salir de la esquina)
ROUTE_BARRIER_EXIT_EXTRA_MM = None  # margen (mm) a las maderas en los primeros 500 mm de la recta (salida de esquina); None = bar_extra
ROUTE_FINAL_D_MM = 640.0       # distancia objetivo a la isla (mm); mas = mas pegado a la pared (640 -> 700: h de llegada al escaneo ~310, el ToF ve mejor las maderas)
ROUTE_FINAL_LEAD_MM = 1300.0
ROUTE_FINAL_PWM = None   # tope de rv desde tc >= ROUTE_FINAL_TC (recta del cajón al final); None = sin tope
ROUTE_PARK_NEAR_PWM = 140       # tope rv cerca del cajon a la salida de la esquina (orillas402/403: rozaba la 1a madera al llegar)
ROUTE_PARK_NEAR_MM = 900.0
ROUTE_PARK_NEAR_PKA_MAX = 100.0
ROUTE_LAP2_PROFILE_TC_MAX = 8   # perfil de pursuit (curvatura vista desde el lookahead) para 4 <= tc < esto; 8 = solo la vuelta 2
ROUTE_FINAL_AFTER_INSIDE = False  # busca la banda exterior tras la última señal que obliga a pasar por dentro
ROUTE_FINAL_W = 20.0
ROUTE_FINAL_HUG_SKIP_WALLSIGN = False  # sin hug final si la señal de entrada de la recta del cajón ya obliga el lado de la pared (orillas640)
ROUTE_FINAL_HUG_SKIP_ROOM_MM = 400.0  # ...solo si entre esa señal y la 1a madera hay menos de esto (None = siempre)
ROUTE_FINAL_HUG_SKIP_EDGE = False  # igual sin señal de entrada: cajón en la orilla (1a madera a < ROOM de la entrada), orillas661

LOC_L23_PAIR_TOL_MM = None  # opt-in: descarta lecturas ToF laterales opuestas que no suman el ancho (tc3..11)

# N20: freno selectivo en curva de vuelta 1 junto a una señal. Opt-in.
# selective: conservar el freno cerca del cajon o de la fila X al salir de curva; fuera rigen other_mm y other_pwm.
ROUTE_L1_CORNER_SIGN = None   # {pwm, mm, radius_mm, unk_only}: tope en curvas cerradas cerca de señales (unk_only: solo asientos sin resolver)

# Corrección de pose con conos confirmados vistos por la cámara (localizer.cam_update, 2026-12-02).
LOC_CAM_MODE = None            # None = apagado, "sombra" = solo log [CAMLOC], "on" = corrige
LOC_CAM_FWD_MIN_MM = 250.0
LOC_CAM_FWD_MAX_MM = 900.0
LOC_CAM_FWD_BIAS_MM = 0.0      # sesgo del pie a lo largo: b0 + K*fwd (764/765/767: -70 + 0.062*fwd)
LOC_CAM_FWD_BIAS_K = 0.0
LOC_CAM_ASSOC_MM = 200.0
LOC_CAM_ALL_SEATS_MM = None   # mm: el pie debe quedar más cerca del asiento confirmado que de cualquier otro asiento (+margen)
ROUTE_FIX_FRONT_SKIP_SIGN = False   # arranque: no usar el ToF frontal mientras la cámara ve una señal enfrente (758/761/764)
ROUTE_FIX_FRONT_MIN_MM = None      # arranque: frontal más corto que esto se ignora aunque la cámara no haya ubicado la señal
# Patinaje (localizer._slip_scale): avance con el volante girado sin que el rumbo cambie no cuenta (769/771).
LOC_SLIP_ESTS = None           # estados del ESP donde se vigila, p. ej. ("I",); None = apagado
LOC_SLIP_SERVO_CENTER = 85.0
LOC_SLIP_WIN_MM = 80.0
LOC_SLIP_MIN_EXP_DEG = 15.0
LOC_SLIP_RATIO = 0.35
LOC_SLIP_SETTLE_MM = 60.0     # tras un cambio grande de servo, no vigilar estos mm
