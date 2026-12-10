"""Regla sorpresa 2026: altura observada -> color de conducción.

No recibe el Field del twin. La única geometría disponible es la calibración
BEV y el montaje de la cámara; los colores visibles se conservan en el informe.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from . import config as C


def opposite(color):
    return {"Red": "Green", "Green": "Red"}[color]


def ground_visible(image, box):
    """Apoyo de piso bajo el bloque; descarta, p. ej., la cima tras una pared.

    Es una compuerta conservadora, no una prueba de ausencia de toda oclusión.
    Se aplica a nuevas clasificaciones especiales, no borra una ya recordada.
    """
    x, y, w, h = map(int, box)
    rows, cols = image.shape[:2]
    patch = image[min(rows,y+h+1):min(rows,y+h+4), max(0,x+w//3):min(cols,x+2*w//3)]
    if not patch.size:
        return False
    hi = patch.max(axis=2).astype(float)
    lo = patch.min(axis=2).astype(float)
    return bool(np.mean((hi >= 70) & ((hi-lo) <= .45*np.maximum(hi,1))) >= .6)


def _red_foreground_box(image, box):
    """Isolate the floor-contacting red face from a reddish object behind it."""
    x, y, w, h = box
    blue, green, red = cv2.split(image[y:y+h, x:x+w].astype(np.float32))
    # The broad Pi HSV mask can connect the dark wine-coloured block behind
    # the small red sign to the bright red face (orillas440).
    core = ((red >= 40) & (blue <= .42*red) & (green <= .60*red)).astype(np.uint8)
    # Pick the vertical extent of the dense foreground, ignoring sparse blur
    # at the join. Keep the full box when there is no clear split at the top.
    rows = np.flatnonzero(np.count_nonzero(core, axis=1) >= .35*w)
    if not rows.size or rows[0] < .15*h or h-1-rows[-1] > .10*h:
        return box
    # A real split has a second, weaker red region above the core. A sparse
    # or dark top alone could be the illuminated face of a normal sign.
    weak_red = (red >= 40) & (green <= .60*red) & (blue > .42*red) & (blue <= .70*red)
    if np.mean(weak_red[:rows[0]]) < .15:
        return box
    cols = np.flatnonzero(np.count_nonzero(core[rows[0]:rows[-1]+1], axis=0) >= .35*len(rows))
    if not cols.size:
        return box
    return (x+int(cols[0]), y+int(rows[0]), int(cols[-1]-cols[0]+1), int(rows[-1]-rows[0]+1))


def _green_core_top(image, box):
    """Recorta la cima del recuadro verde a la primera fila con verde puro.

    orillas551 E/T4: la pared negra (H~20-30, V~35-45) entra en la máscara verde arriba del poste; el
    recuadro empezaba ~30 px arriba de la cima y el verde normal medía 145-150 (se declaraba 150)."""
    x, y, w, h = box
    hsv = cv2.cvtColor(image[y:y+h, x:x+w], cv2.COLOR_BGR2HSV)
    core = (hsv[..., 0] >= 35) & (hsv[..., 0] <= 90) & (hsv[..., 1] >= 60) & (hsv[..., 2] >= 50)
    rows = np.count_nonzero(core, axis=1)
    if rows.max() < 4:
        return box
    top = int(np.flatnonzero(rows >= max(3, .25*rows.max()))[0])
    if top < max(3, .08*h):
        return box
    return (x, y+top, w, h-top)


def _red_core_top(image, box):
    """Recorta la cima del recuadro rojo a la primera fila con rojo puro (SURPRISE_RED_CORE_TOP).

    orillas1035/1036 (CW, S/T1): detrás del muro había gente/gradas guinda oscuro (H 3-4, S 92-108, V 64-70) y la caja
    del rojo normal subía ~20 px arriba de su cima: midió 113-136 a 605-940 mm (1035 lo declaró 150 y lo manejó verde;
    1036 no lo publicó en la vuelta 1). La lata misma es S 176-213, V 115-135."""
    x, y, w, h = box
    hsv = cv2.cvtColor(image[y:y+h, x:x+w], cv2.COLOR_BGR2HSV)
    core = ((hsv[..., 0] <= 10) | (hsv[..., 0] >= 165)) & (hsv[..., 1] >= 150) & (hsv[..., 2] >= 80)
    rows = np.count_nonzero(core, axis=1)
    if rows.max() < 4:
        return box
    top = int(np.flatnonzero(rows >= max(3, .25*rows.max()))[0])
    if top < max(3, .08*h):
        return box
    return (x, y+top, w, h-top)


def _green_core_box(image, box, gap=2):
    """Recuadro del cuerpo verde puro que llega al pie (SURPRISE_GREEN_CORE_BOX).

    orillas827: la máscara Green (V>=25, S>=35) acepta la pared negra (H 35-45, S 55-100, V 31-39). El contorno de
    la lata se une con la pared y con lo que asome encima (hojas de una maceta tras el muro): el normal de N/T3 midió
    153 (se declaró 150, caja 112 px de ancho contra 31 de lata) y el chico de S/T4 midió 76-85 (cima de la pared,
    nunca se declaró 50). La lata es un bloque sólido: desde el pie hacia arriba, filas de verde puro (S>=60, V>=50)
    con al menos la mitad del ancho típico, admitiendo `gap` filas sueltas. Lo que quede separado (hojas) o angosto
    (bordes de pared) no es la lata. Conserva el pie del recuadro original (la metrología se ajustó con él)."""
    x, y, w, h = box
    hsv = cv2.cvtColor(image[y:y+h, x:x+w], cv2.COLOR_BGR2HSV)
    core = (hsv[..., 0] >= 35) & (hsv[..., 0] <= 90) & (hsv[..., 1] >= 60) & (hsv[..., 2] >= 50)
    width = np.count_nonzero(core, axis=1)
    rows = width[width >= 3]
    if rows.size < 4:
        return box
    ok = width >= max(3.0, .5*float(np.median(rows)))
    hits = np.flatnonzero(ok)
    bottom = int(hits[-1])
    if h-1-bottom > max(3, .15*h):
        return box
    top, miss = bottom, 0
    for r in range(bottom-1, -1, -1):
        if ok[r]:
            top, miss = r, 0
        else:
            miss += 1
            if miss > gap:
                break
    cols = np.flatnonzero(np.count_nonzero(core[top:bottom+1], axis=0) >= .35*(bottom-top+1))
    if not cols.size:
        return box
    return (x+int(cols[0]), y+top, int(cols[-1]-cols[0]+1), h-top)


def _green_foreground_box(image, box):
    """Recuadro del verde de enfrente cuando el contorno junta dos verdes (orillas540 E/T1: el cubo chico y el verde
    normal del fondo se ven uno encima del otro y la máscara los une; la cima del recuadro era la del lejano y medía
    90-95 mm a 440-530 mm, fijaba la memoria en 100 y de cerca el 50 (57-60 mm) ya no se aceptaba).
    Por filas: el de enfrente es el bloque de abajo con el ancho de verde puro casi completo; solo separa si arriba
    sigue verde pero mucho más angosto (otro objeto más lejos). Si no, devuelve el recuadro igual."""
    x, y, w, h = box
    hsv = cv2.cvtColor(image[y:y+h, x:x+w], cv2.COLOR_BGR2HSV)
    hue, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    core = (hue >= 35) & (hue <= 90) & (sat >= 60) & (val >= 50)
    width = np.count_nonzero(core, axis=1)
    if width.max() < 8:
        return box
    wide = width >= .6*np.percentile(width, 90)
    rows = np.flatnonzero(wide)
    bottom = int(rows[-1])
    if h-1-bottom > .10*h:
        return box
    top = bottom
    while top > 0 and (wide[top-1] or (top > 1 and wide[top-2])):
        top -= 1
    if top < .15*h:
        return box
    upper = width[:top]
    block = float(np.median(width[top:bottom+1]))
    # Arriba: verde más angosto (el lejano) en buena parte de las filas, con un cuello entre los dos
    # (orillas540: cubo ~50 px, lejano ~25 px, cuello 17-22 px).
    neck = float(width[max(0, top-4):top].min())
    if (np.count_nonzero(upper >= 3) < .5*top or np.median(upper[upper >= 3]) > .7*block
            or neck > .5*block):
        return box
    cols = np.flatnonzero(np.count_nonzero(core[top:bottom+1], axis=0) >= .35*(bottom-top+1))
    if not cols.size:
        return box
    return (x+int(cols[0]), y+top, int(cols[-1]-cols[0]+1), bottom-top+1)


def _magenta_share(image, box):
    """(brillante, magenta oscuro) como fracción de la máscara roja del Pi 5 dentro del recuadro."""
    x, y, w, h = box
    hsv = cv2.cvtColor(image[y:y+h, x:x+w], cv2.COLOR_BGR2HSV).astype(np.int32)
    hue, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    red = ((hue <= 5) | (hue >= 168)) & (sat >= 110) & (val >= 40) & (val <= 235)
    total = max(1, np.count_nonzero(red))
    bright = np.count_nonzero(red & (hue <= 5) & (val >= 100))/total
    magenta = np.count_nonzero(red & (hue >= 168) & (hue <= 179) & (val < 100))/total
    return bright, magenta


def validate_reference(samples):
    table = np.asarray(samples, dtype=float)
    if table.size == 0:
        return
    if (table.ndim != 2 or table.shape[1] != 2 or len(table) < 2
            or not np.isfinite(table).all() or np.any(table[:,1] <= 0)
            or np.any(np.diff(table[:,0]) <= 0)):
        raise ValueError("SURPRISE_NORMAL_HEIGHT_SAMPLES requiere pares ordenados (distancia BEV mm, alto normal px)")


def estimate_height(bev, box, frame_shape, *, camera_height=None, camera_ground=None, allow_top_clipped=False, allow_side_clipped=False):
    """Altura por metrología de una vista, sin asumir distancia por tamaño.

    G proyecta el piso. La columna vertical q cumple G*Cxy + Hcam*q=0
    (el centro óptico se proyecta a cero). Así P(X,Y,z)=G(X,Y,1)+z*q.
    El pie y la cima del bbox aproximan una vertical sobre la cara visible.
    Rechaza recortes por defecto, objetos pequeños y geometría degenerada.
    Los flags de recorte solo se usan para una cota de altura o para reconocer
    una señal normal con margen estrecho.
    """
    x, y, w, h = box
    rows, cols = frame_shape[:2]
    if w < 5 or h < 6 or ((x <= 1 or x+w >= cols-1) and not allow_side_clipped) or (y <= 1 and not allow_top_clipped) or y+h >= rows-1:
        return None
    if getattr(bev, "H", None) is None or getattr(bev, "H_inv", None) is None:
        return None
    mm = C.MM_PER_PX
    ground_to_bev = np.array([[1/mm, 0, C.ROBOT_BEV_X],
                              [0, -1/mm, C.ROBOT_BEV_Y], [0, 0, 1]])
    foot = np.asarray(bev.H) @ np.array([x+(w-1)/2, y+h-1, 1.0])
    if abs(foot[2]) < 1e-9:
        return None
    foot /= foot[2]
    reference = C.SURPRISE_NORMAL_HEIGHT_SAMPLES
    if reference and camera_height is None and not allow_top_clipped:
        table = np.asarray(reference, dtype=float)
        distance = (C.ROBOT_BEV_Y-foot[1])*mm
        if not table[0,0] <= distance <= table[-1,0]:
            return None
        normal_px = float(np.interp(distance, table[:,0], table[:,1]))
        return 100.0*h/normal_px
    hc = float(C.CAMERA_HEIGHT_MM if camera_height is None else camera_height)
    if hc <= 0 or not math.isfinite(hc):
        return None
    if camera_ground is None:
        camera_ground = (C.CAMERA_RIGHT_MM, C.CAMERA_FWD_MM-C.BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM)
    g = np.asarray(bev.H_inv) @ ground_to_bev
    ground = np.array([(foot[0]-C.ROBOT_BEV_X)*mm, (C.ROBOT_BEV_Y-foot[1])*mm, 1.0])
    b = g @ ground
    q = -(g @ np.array([*camera_ground, 1.0])) / hc
    # El centro horizontal del bbox puede moverse entre la cara superior y
    # la base (cubo visto de costado). Su fila superior sí mide la cima:
    # resolver solo esa coordenada evita rechazar señales en los bordes.
    top_y = float(y)
    denominator = top_y*q[2]-q[1]
    if abs(denominator) < 1e-12:
        return None
    z = float((b[1]-top_y*b[2])/denominator)
    if not math.isfinite(z) or not 20 <= z <= float(C.SURPRISE_Z_MAX_MM):
        return None
    return z


def small_object_ok(bev, box, frame_shape, color=""):
    """Compuerta de Vision para blobs < 1000 px (Vision.small_object_filter).

    Entra el chico (50 mm). Con VISION_SMALL_FAR_NORMAL también el normal lejano: pie > SPECIAL_MAX y altura en la
    ventana de SURPRISE_FAR_NORMAL_MAX_MM (orillas656: el verde de E/T3 a 1.3-1.6 m medía 96-116 mm y salía < 1000 px).
    """
    z = estimate_height(bev, box, frame_shape)
    if z is None:
        return False
    tol = float(C.SURPRISE_HEIGHT_TOL_MM)
    if abs(z-50) <= tol:
        return True
    foot = None
    if C.VISION_SMALL_FAR_NORMAL and C.SURPRISE_FAR_NORMAL_MAX_MM and 100-tol <= z <= C.SURPRISE_FAR_NORMAL_MAX_MM:
        x, y, w, h = box
        r = bev.cam_to_bev(x+(w-1)/2, y+h-1)
        foot = None if r is None else (C.ROBOT_BEV_Y-r[1])*C.MM_PER_PX
        if foot is not None and float(C.SURPRISE_SPECIAL_MAX_MM) < foot <= 2200.0:
            return True
    if C.SURPRISE_LOG_WAIT and 70 <= z <= 160:
        if foot is None:
            x, y, w, h = box
            r = bev.cam_to_bev(x+(w-1)/2, y+h-1)
            foot = None if r is None else (C.ROBOT_BEV_Y-r[1])*C.MM_PER_PX
        if foot is not None and 0 < foot <= 2200.0:
            print(f"[SURPRISE] chico fuera {color[:1] or '?'} z={z:.0f} pie={foot:.0f} box={tuple(box)}", flush=True)
    return False


def _magenta_top_trim(image, box):
    """Recorta el magenta de arriba de un recuadro rojo (orillas458-459: el recuadro de un rojo chico de 50 mm
    cubría también el pilar magenta de delante y medía 90 mm). None si no hay esa forma."""
    x, y, w, h = box
    hsv = cv2.cvtColor(image[y:y+h, x:x+w], cv2.COLOR_BGR2HSV).astype(np.int32)
    hue, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    red = (hue <= 8) & (sat >= 110) & (val >= 40) & (val <= 235)
    mag = (hue >= 165) & (hue <= 179) & (sat >= 90) & (val <= 160)
    rows = np.flatnonzero(red.sum(axis=1) >= .35*w)
    if not rows.size:
        return None
    r0, r1 = int(rows[0]), int(rows[-1])
    if r0 < .15*h or h-1-r1 > .10*h or r1-r0+1 < 6:
        return None
    if mag[:r0].sum() < .20*r0*w:          # lo de arriba tiene que ser magenta, no cielo ni pared
        return None
    return (x, y+r0, w, r1-r0+1)


def _seat_memory_ok(candidate, cut):
    """False si el 100 visto cortado (orilla o sin piso) no debe fijar la memoria del seat."""
    return not (C.SURPRISE_CLIP_NO_NORMAL_MEM and candidate == 100 and cut)


def _track_gate(opened, car_mm, edge_mm):
    """Compuerta de asociación de tracks (mm): 140 fijos; abierta, crece hasta edge_mm sin pasar de lo que se movió el carro + holgura."""
    if not opened or car_mm is None or not edge_mm:
        return 140.0
    return max(140.0, min(float(edge_mm), car_mm + C.SURPRISE_EDGE_TRACK_SLACK_MM))


@dataclass
class _Track:
    point: tuple
    visible: str
    candidate: int | None = None
    votes: int = 0
    height: int | None = None
    last: int = 0
    seat: tuple | None = None
    foot0: float | None = None   # distancia de pie al primer voto de la racha actual
    clean_special_votes: int = 0
    refined_vote: bool = False
    pose: tuple | None = None   # pose del carro en la última observación (odometría para la compuerta)
    sin_piso_run: int = 0      # cuadros seguidos sin piso con la racha ya votada (SURPRISE_SIN_PISO_TOL)


class SurpriseInterpreter:
    """Confirma altura antes de publicar color; recuerda la señal por asiento.

    Las observaciones ambiguas no se publican como si fueran normales. Una
    clasificación confirmada puede reutilizarse en un recorte posterior. Los
    bloques especiales requieren varios votos. Un normal a 100±8 mm se
    publica inmediatamente para conservar la reacción durante la salida.
    """
    def __init__(self):
        validate_reference(C.SURPRISE_NORMAL_HEIGHT_SAMPLES)
        self.tracks = []
        self.frame = 0
        self.seats = {}
        self.special_columns = {}
        self.refined_seats = set()
        self.observations = []
        self.first_col = None   # (tramo, columna T2/X1/T1) de la primera señal: la 1a lata del tramo del cajón antes de la 1a esquina

    def reset(self):
        self.__init__()

    def interpret(self, positions, bev, shape, digital=None, image=None, startup=False):
        from .digital_map import _COL, feet_world, _seat_world, _lane_frame
        self.frame += 1
        self.observations = []
        # Arranque (RouteMode.fixed False): los volteos falsos de orillas429/430 fueron aquí y cada uno dispara un replan con alto.
        max_mm = float(C.SURPRISE_START_MAX_MM if startup else C.SURPRISE_SPECIAL_MAX_MM)
        approach_mm = float(C.SURPRISE_START_APPROACH_MM if startup else C.SURPRISE_APPROACH_MM)
        out = {c: [] for c in positions}
        used = set()
        for color in ("Red", "Green"):
            for box in positions.get(color, ()):
                x, y, w, h = box
                refined = False
                if (C.SURPRISE_RED_NOT_MAGENTA and color == "Red" and image is not None
                        and x > 1 and y > 1 and x+w < shape[1]-1 and y+h < shape[0]-1):
                    # Pared magenta oscura de la orilla (orillas441/442): mide 50-63 mm y se declaraba como chico.
                    # Solo se descarta lo que mediría chico; un normal oscuro sigue contando.
                    bright, magenta = _magenta_share(image, box)
                    z = estimate_height(bev, box, shape) if magenta >= .6 and bright < .2 else None
                    if z is not None and abs(z-50) <= C.SURPRISE_HEIGHT_TOL_MM:
                        continue
                if (C.SURPRISE_MAGENTA_TOP_TRIM and color == "Red" and image is not None
                        and x > 1 and y > 1 and x+w < shape[1]-1 and y+h < shape[0]-1):
                    # Solo cuando el recuadro se lee como rojo normal (>= 75 mm): nunca toca un chico ya leído.
                    z0 = estimate_height(bev, box, shape)
                    trimmed = _magenta_top_trim(image, box) if z0 is not None and z0 >= 75 else None
                    if trimmed is not None:
                        z1 = estimate_height(bev, trimmed, shape)
                        if z1 is not None and abs(z1-50) <= C.SURPRISE_HEIGHT_TOL_MM and ground_visible(image, trimmed):
                            box = trimmed
                            x, y, w, h = box
                            refined = True
                if (getattr(C, "SURPRISE_GREEN_CORE_BOX", False) and color == "Green" and image is not None
                        and x > 1 and y > 1 and x+w < shape[1]-1 and y+h < shape[0]-1):
                    core_box = _green_core_box(image, box)
                    if core_box != box:
                        z0, z1 = (estimate_height(bev, box, shape), estimate_height(bev, core_box, shape)) \
                            if C.SURPRISE_LOG_WAIT else (None, None)
                        k0, k1 = (None if z is None else min((50, 100, 150), key=lambda q: abs(q-z)) for z in (z0, z1))
                        if k0 != k1:
                            # Solo cuando cambia la clase (50/100/150): para revisar en pista un 150 real o un chico.
                            print(f"[SURPRISE] core G box={tuple(box)} -> {tuple(core_box)} "
                                  f"z={'-' if z0 is None else f'{z0:.0f}'}->{'-' if z1 is None else f'{z1:.0f}'}", flush=True)
                        box = core_box
                        x, y, w, h = box
                if (getattr(C, "SURPRISE_GREEN_CORE_TOP", False) and color == "Green" and image is not None
                        and x > 1 and y > 1 and x+w < shape[1]-1 and y+h < shape[0]-1):
                    # Solo cuando el recuadro se lee alto (>= 125): un 150 de verdad es verde puro hasta arriba.
                    z0 = estimate_height(bev, box, shape)
                    trimmed = _green_core_top(image, box) if z0 is not None and z0 >= 125 else None
                    if trimmed is not None and trimmed != box:
                        z1 = estimate_height(bev, trimmed, shape)
                        if z1 is not None and abs(z1-100) <= C.SURPRISE_HEIGHT_TOL_MM:
                            box = trimmed
                            x, y, w, h = box
                if (getattr(C, "SURPRISE_RED_CORE_TOP", False) and color == "Red" and image is not None
                        and x > 1 and y > 1 and x+w < shape[1]-1 and y+h < shape[0]-1):
                    # Solo un rojo que no sale normal (> 100+8) y solo si el recorte lo deja normal: un 150 de verdad
                    # es rojo puro hasta arriba y no se recorta.
                    z0 = estimate_height(bev, box, shape)
                    trimmed = _red_core_top(image, box) if z0 is not None and z0 > 108 else None
                    if trimmed is not None and trimmed != box:
                        z1 = estimate_height(bev, trimmed, shape)
                        if z1 is not None and abs(z1-100) <= C.SURPRISE_HEIGHT_TOL_MM:
                            box = trimmed
                            x, y, w, h = box
                if (C.SURPRISE_GREEN_FOREGROUND and color == "Green" and image is not None
                        and x > 1 and y > 1 and x+w < shape[1]-1 and y+h < shape[0]-1):
                    foreground = _green_foreground_box(image, box)
                    if foreground != box:
                        z = estimate_height(bev, foreground, shape)
                        fx, fy, fw, fh = foreground
                        ffoot = bev.cam_to_bev(fx+(fw-1)/2, fy+fh-1)
                        if (z is not None and abs(z-50) <= C.SURPRISE_HEIGHT_TOL_MM
                                and fh <= C.SURPRISE_SMALL_HW_MAX*fw
                                and ffoot is not None and (C.ROBOT_BEV_Y-ffoot[1])*C.MM_PER_PX <= max_mm
                                and ground_visible(image, foreground)):
                            box = foreground
                            x, y, w, h = box
                            refined = True
                if (C.SURPRISE_RED_FOREGROUND and color == "Red" and image is not None
                        and x > 1 and y > 1 and x+w < shape[1]-1 and y+h < shape[0]-1):
                    foreground = _red_foreground_box(image, box)
                    if foreground != box:
                        z = estimate_height(bev, foreground, shape)
                        fx, fy, fw, fh = foreground
                        ffoot = bev.cam_to_bev(fx+(fw-1)/2, fy+fh-1)
                        if (z is not None and abs(z-50) <= C.SURPRISE_HEIGHT_TOL_MM
                                and fh <= C.SURPRISE_SMALL_HW_MAX*fw
                                and ffoot is not None and (C.ROBOT_BEV_Y-ffoot[1])*C.MM_PER_PX <= max_mm
                                and ground_visible(image, foreground)):
                            box = foreground
                            x, y, w, h = box
                            refined = True
                # Si el pie sale del cuadro, no inventar su posición usando
                # el borde de la imagen: ObstacleMemory sigue con la anterior.
                foot = bev.cam_to_bev(x+(w-1)/2, y+h-1) if y+h < shape[0]-1 else None
                point = None
                seat = None
                near_col = None
                if foot is not None:
                    point = ((foot[0]-C.ROBOT_BEV_X)*C.MM_PER_PX,
                             (C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX)
                    if digital is not None and digital.direction is not None:
                        world = feet_world([(*foot, color)], digital.pose_xy, digital._view_heading)
                        if world:
                            point = world[0][:2]
                            ranked = sorted((math.hypot(point[0]-sx, point[1]-sy), (sec, sid))
                                            for sec in ("N", "E", "S", "W") for sid, sx, sy in _seat_world(sec))
                            if ranked[0][0] < 350:
                                near_col = (ranked[0][1][0], _COL[ranked[0][1][1]])
                            if ranked[0][0] < 160 and ranked[1][0]-ranked[0][0] > 40:
                                seat = ranked[0][1]
                            else:
                                # orillas399-401: el cubo chico en la orilla de E caía a >160 mm de su asiento en todas
                                # las vueltas (seat=None): nunca se volteaba y la ruta lo pasaba como rojo. Si un solo
                                # asiento ya confirmado con este color visible queda cerca, es esa lata.
                                near = [k for d, k in ranked if d <= 350
                                        and getattr(digital, "confirmed", {}).get(k) == color]
                                if len(near) == 1:
                                    seat = near[0]
                column = (seat[0], _COL[seat[1]], color) if seat is not None else None
                height = estimate_height(bev, box, shape)
                red_gain = getattr(C, "SURPRISE_RED_Z_GAIN", None)
                if red_gain and color == "Red" and height is not None and foot is not None:
                    # orillas743-749 (replay de _cam.bin, 1859 cuadros 600-900 mm): el rojo normal mide 88 (63% cae en
                    # 100±14) y a 900-1200 mide 83 (29%); el verde normal mide 97-103 con la misma cámara, así que no es
                    # la calibración sino la caja del rojo. S/T2R de 748 midió 81-88 a 670 mm y se confirmó 0.45 s tarde.
                    g = np.asarray(red_gain, dtype=float)
                    height *= float(np.interp((C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX, g[:, 0], g[:, 1]))
                side_small = False   # chico medido con la caja cortada solo de lado (cima y pie enteros)
                if height is None and (x <= 1 or x+w >= shape[1]-1):
                    partial = estimate_height(bev, box, shape, allow_side_clipped=True)
                    if partial is not None and abs(partial-100) <= 8:
                        height = partial
                    elif (partial is not None and C.SURPRISE_SIDE_CLIP_SMALL
                          and abs(partial-50) <= float(C.SURPRISE_HEIGHT_TOL_MM)):
                        # orillas558/561/562: el verde 50 de E/T1 salió de la esquina N->E cortado en la orilla derecha
                        # 20 cuadros (53-58 mm) y nunca se midió; la ruta lo pasó por fuera. El ancho cortado no dice forma.
                        height, side_small = partial, True
                clipped_tall = False
                if height is None and y <= 1 and not C.SURPRISE_NORMAL_HEIGHT_SAMPLES:
                    lower = estimate_height(bev, box, shape, allow_top_clipped=True)
                    clipped_tall = lower is not None and lower >= 125
                candidate = 150 if clipped_tall else None if height is None else min((50, 100, 150), key=lambda z: abs(z-height))
                # Banco 12-05 (calib a3aa6829): el 150 mide 123-133 de 0.5 a 1.5 m. Normales reales 1013-1021 a <=800 mm:
                # rojo <=116, verde <=106. De cerca el corte 100/150 baja de 125 (clase más cercana) a este valor.
                near_min = getattr(C, "SURPRISE_TALL_NEAR_MIN_MM", None)
                # orillas1132 E/T3: rojo normal movido contra la pared negra midió 122-125 a ~800 mm y se declaró 150.
                # Los rojos 150 reales con la calib 27d446fa miden 143-160 (1119/1124/1129); los verdes 150 bajan a 130
                # (1131), así que el corte de cerca sube solo para el rojo. Entre 100+tol y este corte el rojo es normal.
                red_near = getattr(C, "SURPRISE_TALL_NEAR_MIN_RED_MM", None)
                if red_near is not None and color == "Red":
                    near_min = red_near
                    if (candidate == 150 and not clipped_tall and height is not None and height < float(red_near)
                            and foot is not None
                            and (C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX <= float(C.SURPRISE_TALL_NEAR_MM)):
                        candidate = 100
                if (near_min is not None and candidate == 100 and height >= float(near_min) and foot is not None
                        and (C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX <= float(C.SURPRISE_TALL_NEAR_MM)):
                    candidate = 150
                # De cerca (pie <= SURPRISE_TALL_NEAR_MM) entre 100 y 150 gana la clase más cercana (corte 125): el
                # 150 de N/T3 se mide 128-141 a 540-700 mm (orillas601-604; 604 nunca juntó racha y chocó con la
                # isla); los normales cercanos de 590-603 no pasan de 117. De lejos un verde normal llega a 126-134
                # (599/600) y por arriba de 150 la sobreestimación es real (orillas551): ahí sigue la tolerancia.
                near_tall = (candidate == 150 and height is not None and height <= 150+float(C.SURPRISE_HEIGHT_TOL_MM) and foot is not None
                             and (C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX <= float(C.SURPRISE_TALL_NEAR_MM))
                # orillas1036: el rojo normal de S/T1 midió 114-124 a 0.78-0.94 m (caja limpia) y entre 100+tol y near_min
                # no era ni normal ni alto: sin votos en la vuelta 1. Debajo de near_min es normal (de cerca ya es el corte).
                normal_gap = near_min is not None and candidate == 100 and height < float(near_min)
                if (candidate is not None and not clipped_tall and abs(candidate-height) > float(C.SURPRISE_HEIGHT_TOL_MM)
                        and not near_tall and not normal_gap):
                    candidate = None
                # orillas1020: un rojo normal con la cima perdida contra la luz midió 61-68 y se declaró 50. Con la
                # calibración a3aa6829 el 50 real mide 39-51 de 260 a 990 mm (1013-1021, también girando a 117°/s).
                small_max = getattr(C, "SURPRISE_SMALL_MAX_MM", None)
                if candidate == 50 and small_max is not None and height > float(small_max):
                    candidate = None
                # 946-953: verdes normales leídos 126-139 (la pared negra infla la caja verde) se volteaban a rojo y se
                # pasaban del lado equivocado 3 vueltas (947, 951); las altas reales (rojas) miden 141-163.
                if candidate == 150 and color == "Green" and height is not None and height < float(C.SURPRISE_GREEN_TALL_MIN_MM):
                    candidate = None
                # 948-954: el rojo normal mide <=131 a cualquier distancia; el 150 (N/T3) 142-180 y de lejos >180, que se
                # tiraba como caja mala: 954 lo confirmó a 723 mm y le pegó. Rojo >= RED_TALL_MIN = 150 sin tope de arriba.
                red_tall = (color == "Red" and float(C.SURPRISE_RED_TALL_MIN_MM) > 0.0 and height is not None
                            and height >= float(C.SURPRISE_RED_TALL_MIN_MM))
                if red_tall:
                    candidate = 150
                # orillas575/653/656: lejos (pie > SPECIAL_MAX) el normal se lee ALTO en el Pi 5 (96-143 mm a 1-2 m). Fuera de
                # 100±tol la lata no salía, ni al mapa: el verde de E/T3 detrás del rojo de E/T2 entraba hasta tenerlo a 400 mm
                # (656, choque con la isla) o en la vuelta 3 (653, choque con la pared); a ratos se declaraba 150 (575).
                foot_mm = (C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX if foot is not None else None
                # Siempre más allá de SPECIAL_MAX (no del tope de arranque de 400): el 150 se lee 128-141 a 540-700 mm (604).
                far_normal = bool(C.SURPRISE_FAR_NORMAL_MAX_MM and height is not None and foot_mm is not None
                                  and foot_mm > max(max_mm, float(C.SURPRISE_SPECIAL_MAX_MM))
                                  and 100-float(C.SURPRISE_HEIGHT_TOL_MM) <= height <= C.SURPRISE_FAR_NORMAL_MAX_MM)
                if far_normal:
                    candidate = 100
                if (C.SURPRISE_DEFER_AMBIGUOUS_TALL and candidate == 150
                        and foot_mm is not None and foot_mm > 750
                        and height is not None and height < 132):
                    # orillas689: un normal midió 126-127 mm a ~790 mm. Esperar otra vista.
                    candidate = None
                supported = image is None or ground_visible(image, box)
                sin_piso = candidate in (50, 150) and not supported
                if sin_piso:
                    candidate = None
                # orillas413: el rojo normal en la orilla izquierda, girando, midió 61 mm y se manejó como verde.
                edge = x < C.SURPRISE_EDGE_PX or x+w > shape[1]-C.SURPRISE_EDGE_PX
                # orillas427: el verde chico salió de la esquina pegado a la orilla (x<48) y no se confirmó hasta tenerlo encima:
                # lo golpeó. La forma no depende de la distorsión: el chico se ve ~cuadrado (alto/ancho 0.8-1.1), el normal alto (>=1.4).
                squat = h <= C.SURPRISE_SMALL_HW_MAX*w
                if candidate == 50 and not squat and not side_small:
                    candidate = None
                if candidate == 50 and edge and not (squat or side_small):
                    candidate = None
                # La franja lateral es un problema para el falso 50. Una cara alta
                # completa conserva cima y pie mientras cruza esa franja (orillas599).
                if candidate == 150 and edge and (x <= 1 or x+w >= shape[1]-1 or y <= 1):
                    candidate = None
                if (candidate == 150 and seat is not None and getattr(digital, "_tc", 0) >= 4
                        and getattr(digital, "confirmed", {}).get(seat) == color
                        and (foot is None or (C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX > 500.0)):
                    # orillas597: un verde ya mapeado se leyó de lejos como 150
                    # en la vuelta 3. Para cambiarlo, exigir una racha ya cerca.
                    candidate = None
                # orillas425: a 1.3-1.4 m tres normales (S/T2, N/T1, W/T1) midieron 40-58 mm y se manejaron volteados; de cerca la altura sí sirve.
                if candidate in (50, 150) and (foot is None or (C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX > ((C.SURPRISE_RED_TALL_MAX_MM or C.SURPRISE_TALL_MAX_MM) if red_tall else C.SURPRISE_TALL_MAX_MM if candidate == 150 else max_mm)):
                    candidate = None
                track = None
                # orillas442: el pie del chico W/T2 saltó 200-360 mm entre cuadros sin piso y en la orilla y el track se partía.
                # La compuerta solo se abre en ese caso, con seat y racha de votos del mismo seat, altura plausible de pilar
                # (no 37 mm) y no más que lo que se movió el carro (odometría) + holgura.
                racha = seat is not None and any(t.seat == seat and t.votes and t.visible == color and self.frame-t.last <= 5 for t in self.tracks)
                opened = bool(C.SURPRISE_EDGE_TRACK_MM) and (edge or not supported or not C.SURPRISE_EDGE_TRACK_EDGE_ONLY) and racha and height is not None and abs(height-50) <= C.SURPRISE_EDGE_TRACK_BAND_MM
                pose_now = tuple(digital.pose_xy) if digital is not None and getattr(digital, "pose_xy", None) is not None else None
                if point is not None:
                    choices = []
                    for i, t in enumerate(self.tracks):
                        if i in used or t.visible != color or self.frame-t.last > 5 or not (t.seat is None or seat is None or t.seat == seat):
                            continue
                        car = math.dist(pose_now[:2], t.pose[:2]) if (opened and pose_now is not None and t.pose is not None) else None
                        d = math.dist(point, t.point)
                        gate = _track_gate(opened, car, C.SURPRISE_EDGE_TRACK_MM)
                        if far_normal and C.SURPRISE_FAR_TRACK_FRAC:
                            # El pie lejano brinca entre cuadros (orillas653: 150-370 mm a 1.2-1.6 m): con 140 fijos cada
                            # cuadro abría un track nuevo y la racha de 3 del normal nunca se juntaba.
                            gate = max(gate, float(C.SURPRISE_FAR_TRACK_FRAC)*foot_mm)
                        if d < gate:
                            choices.append((d, i, t))
                    if choices:
                        # Con la compuerta abierta gana el track más reciente: uno viejo y más cerca le quitaba el cuadro al chico activo.
                        order = (lambda item: (-item[2].last, item[0])) if opened else (lambda item: item[0])
                        _, i, track = min(choices, key=order)
                        used.add(i)
                    if track is None:
                        track = _Track(point, color)
                        self.tracks.append(track)
                        used.add(len(self.tracks)-1)
                    previous_seat = track.seat
                    consecutive = track.last == self.frame - 1
                    track.point, track.last, track.seat, track.pose = point, self.frame, seat, pose_now
                    if (previous_seat in self.refined_seats and previous_seat != seat
                            and track.height == 50):
                        track.height = None
                    if seat in self.seats:
                        saved_color, saved_height = self.seats[seat]
                        if saved_color == color and (seat not in self.refined_seats or candidate == 50):
                            track.height = saved_height
                    late_tall = candidate == 150 and getattr(digital, "_tc", 0) >= 4
                    if (candidate == 50 or late_tall) and self.seats.get(seat) == (color, 100):
                        # La altura no cambia entre vueltas. Una medida normal ya
                        # asentada protege tanto de una cima perdida (397) como de una
                        # sobreestimación del contorno (597).
                        candidate = None
                    special = self.special_columns.get(column)
                    if special is not None:
                        track.height = special
                        # Un 100 limpio y centrado, confirmado en varios cuadros, deshace un especial mal leído.
                        if candidate == 100 and (edge or abs(height-100) > 8):
                            candidate = None
                    # El pie puede alejarse mientras la cámara termina de girar.
                    # Solo abre la compuerta con medidas cercanas y dentro de ±4 mm.
                    if (C.SURPRISE_CLEAN_SPECIAL_EARLY and candidate in (50, 150)
                            and supported and not edge and foot_mm is not None and 0 < foot_mm <= 500.0
                            and height is not None and abs(height - candidate) <= 4.0):
                        same_run = consecutive and candidate == track.candidate and seat == previous_seat
                        track.clean_special_votes = (track.clean_special_votes + 1) if same_run else 1
                    else:
                        track.clean_special_votes = 0
                    if candidate is not None and (supported or track.height in (None, candidate)):
                        track.votes = track.votes+1 if candidate == track.candidate else 1
                        track.sin_piso_run = 0
                        track.refined_vote = refined or (track.votes > 1 and track.refined_vote)
                        if track.votes == 1:
                            track.foot0 = (C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX if foot is not None else None
                        track.candidate = candidate
                        # orillas452: un solo cuadro de 104 mm en W/T2 fijó la memoria 100 y bloqueó el chico 28 cuadros.
                        one_vote = candidate == 100 and track.height in (None, 100) and abs(height-100) <= 8
                        if one_vote and C.SURPRISE_NORMAL_MEM3:
                            one_vote = False
                        required = 1 if one_vote else int(C.SURPRISE_CONFIRM_FRAMES)
                        # orillas429/430: a 540-600 mm el verde normal mide 48-57 igual que el chico real, así que no se
                        # declara 50/150 con una sola mirada de lejos: la racha de votos debe acercarse SURPRISE_APPROACH_MM
                        # (el normal sube de 48 a 80 al acercarse; el chico se queda en 50-62).
                        approached = (candidate == 100 or track.foot0 is None or foot is None
                                      or track.foot0-(C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX >= approach_mm)
                        if track.votes >= required and (approached or track.clean_special_votes >= required):
                            if candidate in (50, 150) and track.height != candidate:
                                measured = round(height, 1) if height is not None else ">=125"
                                print(f"[SURPRISE] visible={color} driving={opposite(color)} "
                                      f"height={candidate} estimate={measured} seat={seat}", flush=True)
                            track.height = candidate
                            if candidate == 100:
                                self.special_columns.pop(column, None)
                            # orillas452-454: un 100 visto cortado en la orilla o sin piso no es tamaño medido (el carro iba pegado a la pared).
                            if seat is not None and _seat_memory_ok(candidate, edge or not supported):
                                self.seats[seat] = (color, candidate)
                                if candidate == 50 and (track.refined_vote or seat in self.refined_seats):
                                    # Un recorte dentro de un contorno mixto no autoriza
                                    # a rotular otros contornos de la misma columna.
                                    self.refined_seats.add(seat)
                                else:
                                    self.refined_seats.discard(seat)
                                    if candidate in (50, 150) and x > 1 and x+w < shape[1]-1:
                                        self.special_columns[column] = candidate
                    else:
                        # orillas442: un cuadro sin piso en la orilla borraba la racha del chico (W/T2, cuadros 219-223).
                        if sin_piso and track.votes and track.sin_piso_run < C.SURPRISE_SIN_PISO_TOL:
                            track.sin_piso_run += 1
                        else:
                            track.votes = 0
                            track.candidate = None
                            # Un especial sin asiento no es permanente: orillas429 declaró 50 al verde normal a 540 mm (estimó 48)
                            # y lo siguió tratando como 50 hasta 200 mm aunque de cerca midió 62-82. Si ya en la zona fiable
                            # (pie <= SPECIAL_MAX) y sin recorte la altura contradice la declarada, se retira.
                            if (track.height in (50, 150) and special is None and height is not None and not edge
                                    and foot is not None and (C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX <= (C.SURPRISE_TALL_MAX_MM if track.height == 150 else max_mm)
                                    and abs(height-track.height) > float(C.SURPRISE_HEIGHT_TOL_MM)):
                                track.height = None
                confirmed = track.height if track is not None else None
                # Regla sorpresa: la primera señal nunca es especial. En el tramo del cajón solo hay latas en el carril
                # interior (T2/X1/T1 = columnas a lo largo); la primera que se ve antes de la 1a esquina es la primera
                # señal. Solo esa columna: con T1+T2 la otra queda atrás y es la última señal, que sí puede ser especial.
                # orillas1030: el verde de W/T2 al salir medía 84 o tenía la cima cortada y no salió ni como verde.
                # No antes de fijar el cajón (startup): 1032/1034/1037 fijaban la columna con el rojo de S/T3 visto con la
                # pose aún ~770 mm corrida a lo largo; cayó en la del verde de W/T2 por suerte.
                if (C.SURPRISE_FIRST_SIGN_NORMAL and self.first_col is None and near_col is not None and not startup
                        and near_col[0] == getattr(digital, "parking", None) and getattr(digital, "_tc", 0) < 1):
                    # Solo si la lata queda ADELANTE del carro a lo largo del carril. orillas1031 (CW): la maniobra de
                    # salida giró ~100° y vio W/T2 a 15-22 cm, 160 mm ATRÁS del carro: esa es la última señal de la
                    # vuelta y sí puede ser especial. 1030 (CCW, la primera de verdad) quedó +80..+101 mm adelante; los
                    # 50 mm de margen cargan el error de pose al lado seguro (sin exentar = como antes).
                    _x0, _y0, sn, cs = _lane_frame(near_col[0], digital.direction)
                    car = digital.pose_xy
                    if (point[0]-car[0])*sn + (point[1]-car[1])*cs > 50.0:
                        self.first_col = near_col
                if C.SURPRISE_FIRST_SIGN_NORMAL and near_col is not None and near_col == self.first_col and track is not None:
                    confirmed = 100
                logical = opposite(color) if confirmed in (50, 150) else color if confirmed == 100 else None
                self.observations.append(dict(box=tuple(box), visible=color, driving=logical,
                                              height_mm=height, confirmed_mm=confirmed, seat=seat, ground_support=supported,
                                              foot_distance_mm=((C.ROBOT_BEV_Y-foot[1])*C.MM_PER_PX if foot is not None else None)))
                position_valid = foot is not None and (confirmed == 100 or (confirmed == 50 and side_small)
                                                       or (x > 1 and x+w < shape[1]-1))
                self.observations[-1]["position_valid"] = position_valid
                if logical is not None and position_valid:
                    out.setdefault(logical, []).append(box)
                elif C.SURPRISE_LOG_WAIT and foot_mm is not None and foot_mm <= 2200.0:
                    # Lata que la cámara ve y que no sale (ni al mapa ni a la línea): altura, clase y racha.
                    pw = None if point is None else f"({point[0]:.0f},{point[1]:.0f})"
                    print(f"[SURPRISE] espera {color[0]} z={'-' if height is None else f'{height:.0f}'} "
                          f"c={candidate} pie={foot_mm:.0f} v={track.votes if track is not None else '-'} "
                          f"alto={confirmed} seat={'-' if seat is None else '/'.join(seat)} w={pw} "
                          f"box=({x},{y},{w},{h}) lejos={int(far_normal)} borde={int(edge)} piso={int(supported)}",
                          flush=True)
        self.tracks = [t for t in self.tracks if self.frame-t.last <= 5]
        return out
