# Geometria del parking paralelo: pared exterior y=0, cajon x 0..264, y 0..200,
# madera 1 (la de atras) x -20..0, madera 2 (la que acabas de pasar) x 264..284.
# Carro avanza +x con la pared a la derecha; ref = centro del eje trasero.
import math, itertools, sys
L, W, WB, RO = 176.0, 125.0, 113.0, 21.8
FO = L - WB - RO
R_REV, R_FWD = 165.0, 160.0      # radios a tope (eje trasero) medidos: reversa 16-17 cm, adelante lento 145/172
BOX = 264.0; DEPTH = 200.0; BW = 20.0
OBST = [(-BW, 0.0, 0.0, DEPTH), (BOX, BOX+BW, 0.0, DEPTH), (-2000, 2000, -500, 0.0)]  # x0,x1,y0,y1
STEP = 2.0
def corners(x, y, p):
    c, s = math.cos(p), math.sin(p)
    out = []
    for a, b in ((-RO, -W/2), (WB+FO, -W/2), (WB+FO, W/2), (-RO, W/2)):
        out.append((x + a*c - b*s, y + a*s + b*c))
    return out
def body_pts(x, y, p):
    cs = corners(x, y, p); pts = []
    for i in range(4):
        (ax, ay), (bx, by) = cs[i], cs[(i+1) % 4]
        n = 12
        for k in range(n):
            t = k/n; pts.append((ax+(bx-ax)*t, ay+(by-ay)*t))
    return pts
def clearance(x, y, p):
    """min distance from car outline to obstacles (negative-ish => 0 if inside)"""
    m = 1e9
    for (px, py) in body_pts(x, y, p):
        for (x0, x1, y0, y1) in OBST:
            dx = max(x0-px, 0, px-x1); dy = max(y0-py, 0, py-y1)
            if dx == 0 and dy == 0: return 0.0
            m = min(m, math.hypot(dx, dy))
    return m
def ray(x, y, p, back=True):
    """ToF trasero (o frontal) sobre el eje del carro: distancia al primer obstaculo"""
    c, s = math.cos(p), math.sin(p)
    if back: ox, oy, dx, dy = x - RO*c, y - RO*s, -c, -s
    else:    ox, oy, dx, dy = x + (WB+FO)*c, y + (WB+FO)*s, c, s
    best = 2000.0
    for (x0, x1, y0, y1) in OBST:
        tmin, tmax = 0.0, 2000.0; ok = True
        for o, d, lo, hi in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
            if abs(d) < 1e-9:
                if o < lo or o > hi: ok = False
            else:
                t1, t2 = (lo-o)/d, (hi-o)/d
                if t1 > t2: t1, t2 = t2, t1
                tmin, tmax = max(tmin, t1), min(tmax, t2)
        if ok and tmin <= tmax: best = min(best, tmin)
    return best
def move(st, direction, curv, stop, marg, maxmm=600):
    """direction +1 adelante / -1 reversa; curv = dpsi/ds (por mm recorrido hacia adelante)"""
    x, y, p = st; s = 0.0; mc = 1e9
    while s < maxmm:
        ds = direction*STEP
        if curv == 0:
            x += ds*math.cos(p); y += ds*math.sin(p)
        else:
            p2 = p + ds*curv; r = 1/curv
            x += r*(math.sin(p2)-math.sin(p)); y -= r*(math.cos(p2)-math.cos(p)); p = p2
        s += STEP
        c = clearance(x, y, p); mc = min(mc, c)
        if c < marg: return (x, y, p), True, mc   # el ToF/esquina corta antes de tocar
        if stop(x, y, p): return (x, y, p), True, mc
    return (x, y, p), True, mc
def inside(x, y, p):
    return all(0 <= cx <= BOX and 0 <= cy <= DEPTH for cx, cy in corners(x, y, p))
def maniobra(s_lat, e, th1, cstop, th2, marg=8.0, verbose=False):
    """s_lat: hueco lado del carro-pared (lo que lee el ToF lateral, mm); e: eje trasero pasado la cara de afuera de la madera 2 (mm)"""
    st = (BOX + BW + e, s_lat + W/2, 0.0); log = []; mcs = []
    t1, t2 = math.radians(th1), math.radians(th2)
    # 1) reversa EXT hasta th1 (en reversa con volante a la pared la nariz sube)
    st, ok, mc = move(st, -1, -1/R_REV, lambda x, y, p: p >= t1, marg); mcs.append(mc)
    if not ok: return None
    # 2) reversa recta hasta que el ToF trasero lea cstop
    st, ok, mc = move(st, -1, 0, lambda x, y, p: ray(x, y, p) <= cstop, marg); mcs.append(mc)
    if not ok: return None
    # 3) reversa INT hasta th2 o ToF trasero 15 mm
    st, ok, mc = move(st, -1, 1/R_REV, lambda x, y, p: p <= t2 or ray(x, y, p) <= 15, marg); mcs.append(mc)
    if not ok: return None
    # 4..) zigzag: adelante EXT (baja theta) / reversa INT, hasta |th|<=2 grados
    for k in range(6):
        if abs(math.degrees(st[2])) <= 2: break
        if k % 2 == 0:
            st, ok, mc = move(st, +1, -1/R_FWD, lambda x, y, p: p <= math.radians(1) or ray(x, y, p, False) <= 15, marg)
        else:
            st, ok, mc = move(st, -1, 1/R_REV, lambda x, y, p: p <= math.radians(1) or ray(x, y, p) <= 15, marg)
        mcs.append(mc)
        if not ok: return None
    x, y, p = st
    if not inside(x, y, p) or abs(math.degrees(p)) > 4: return None
    return dict(fin=(x, y, math.degrees(p)), margen=min(mcs), moves=len(mcs), cola=x - RO - 0, ytope=y + W/2)
if __name__ == "__main__":
    import json
    res = {}
    for s_lat in range(170, 341, 10):
        for th1 in range(30, 76, 5):
            for cs in (20, 40, 60, 80):
                for th2 in (10, 15, 20):
                    for e in range(-200, 301, 10):
                        r = maniobra(s_lat, e, th1, cs, th2)
                        if r: res.setdefault((s_lat, th1, cs, th2), []).append((e, r['margen'], r['moves']))
    json.dump({"|".join(map(str, k)): v for k, v in res.items()}, open(sys.argv[1], "w"))

def plan(s_lat, th1, yf=100.0, xf=66.0):
    """e (eje trasero pasado la cara de afuera de la madera 2) y el ToF trasero al final de la recta"""
    t = math.radians(th1); y0 = s_lat + W/2
    d = (y0 - 2*R_REV*(1-math.cos(t)) - yf)/math.sin(t)
    e = xf + 2*R_REV*math.sin(t) + d*math.cos(t) - (BOX+BW)
    # punto al final de la recta
    x1 = BOX+BW+e - R_REV*math.sin(t) - d*math.cos(t); y1 = y0 - R_REV*(1-math.cos(t)) - d*math.sin(t)
    return e, d, ray(x1, y1, t), (x1, y1)
def maniobra2(s_real, e_real, th1, cstop, th2=12.0, marg=8.0):
    st = (BOX+BW+e_real, s_real+W/2, 0.0); mcs = []
    t1 = math.radians(th1)
    st, ok, mc = move(st, -1, -1/R_REV, lambda x, y, p: p >= t1, marg); mcs.append(mc)
    st, ok, mc = move(st, -1, 0, lambda x, y, p: ray(x, y, p) <= cstop, marg); mcs.append(mc)
    st, ok, mc = move(st, -1, 1/R_REV, lambda x, y, p: p <= math.radians(th2) or ray(x, y, p) <= 15, marg); mcs.append(mc)
    n = 3
    for k in range(8):
        if abs(math.degrees(st[2])) <= 2: break
        if k % 2 == 0:
            st, ok, mc = move(st, +1, -1/R_FWD, lambda x, y, p: p <= math.radians(1) or ray(x, y, p, False) <= 15, marg)
        else:
            st, ok, mc = move(st, -1, 1/R_REV, lambda x, y, p: p <= math.radians(1) or ray(x, y, p) <= 15, marg)
        mcs.append(mc); n += 1
    x, y, p = st
    ok = inside(x, y, p) and abs(math.degrees(p)) <= 4
    return ok, (round(x), round(y), round(math.degrees(p), 1)), n, min(mcs)
