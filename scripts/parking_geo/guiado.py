"""Logger + mando del PARK_TEST_GUIADO por el USB del ESP.

  python guiado.py log [COM9]     abre el puerto, guarda todo en guiado_<fecha>.log y escucha mandos
                                  (teclas i/d/c/m/z en esta consola, o por UDP 127.0.0.1:5077)
  python guiado.py send i         manda un mando al logger que ya corre (i izq, d der, c centro, m marca, z cero)
  python guiado.py resumen <log>  tramos por volante: od, yaw, ToF al inicio/fin de cada uno

El ESP imprime "G,ms,fase,sub,od_mm,yaw_deg,servo,tL,tR,tB,tF,v". Abrir el puerto NO debe resetear el ESP
(DTR/RTS en bajo antes de abrir), pero si lo resetea basta con volver a dar GO.
"""
import os, sys, time, socket, threading, datetime

BAUD = 460800
UDP = ("127.0.0.1", 5077)
AQUI = os.path.dirname(os.path.abspath(__file__))


def log(port="COM9"):
    import serial
    ser = [None]

    def abrir():
        while True:
            try:
                s = serial.Serial()
                s.port, s.baudrate, s.timeout = port, BAUD, 0.1
                s.dtr = False; s.rts = False
                s.open(); return s
            except Exception:
                time.sleep(0.5)
    ser[0] = abrir()
    fn = os.path.join(AQUI, "guiado_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".log")
    out = open(fn, "a", encoding="utf-8", buffering=1)
    print("log ->", fn, flush=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sock.bind(UDP); sock.settimeout(0.05)

    def _w(ch):
        try:
            ser[0].write(ch.encode())
        except Exception:
            print("(sin USB: mando perdido)", flush=True)

    def mandos():
        try:
            import msvcrt
        except ImportError:
            msvcrt = None
        while True:
            try:
                data, _ = sock.recvfrom(16)
                for ch in data.decode(errors="ignore"):
                    if ch in "idcmzIDCMZ": _w(ch); out.write(f"# {time.time():.3f} MANDO {ch}\n")
            except socket.timeout:
                pass
            if msvcrt and msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in "idcmzIDCMZ": _w(ch); out.write(f"# {time.time():.3f} MANDO {ch}\n")
    threading.Thread(target=mandos, daemon=True).start()
    ultimo = 0.0
    while True:
        try:
            line = ser[0].readline().decode(errors="ignore").rstrip()
        except Exception:
            print("USB desconectado, esperando...", flush=True); out.write(f"# {time.time():.3f} USB DESCONECTADO\n")
            try: ser[0].close()
            except Exception: pass
            ser[0] = abrir(); print("USB reconectado", flush=True); out.write(f"# {time.time():.3f} USB RECONECTADO\n")
            continue
        if not line:
            continue
        out.write(f"{time.time():.3f} {line}\n")
        if not line.startswith("G,"):
            print(line, flush=True)
        elif time.time() - ultimo > 1.0:   # un resumen por segundo
            ultimo = time.time(); print(line, flush=True)


def send(ch):
    socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(ch.encode(), UDP)


def resumen(fn):
    rows = []
    for line in open(fn, encoding="utf-8"):
        p = line.split(" ", 1)
        if len(p) == 2 and p[1].startswith("G,"):
            f = p[1].strip().split(",")[1:]
            if len(f) >= 11:
                rows.append([float(x) for x in f])
        elif "G " in line and "G," not in line:
            print(line.strip())
    tramo = None
    for r in rows:
        ms, fase, sub, od, yaw, srv, tL, tR, tB, tF, v = r[:11]
        key = (int(fase), int(srv))
        if tramo is None or key != tramo[0]:
            if tramo: _imp(tramo)
            tramo = [key, r, r]
        tramo[2] = r
    if tramo: _imp(tramo)


def _imp(t):
    (fase, srv), a, b = t
    print(f"fase {fase} servo {srv:3d}: od {a[3]:7.0f} -> {b[3]:7.0f} ({b[3]-a[3]:+6.0f} mm)  yaw {a[4]:6.1f} -> {b[4]:6.1f}"
          f"  fin tL {b[6]:.0f} tR {b[7]:.0f} tB {b[8]:.0f} tF {b[9]:.0f}")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "log"
    if cmd == "log": log(sys.argv[2] if len(sys.argv) > 2 else "COM9")
    elif cmd == "send": send(sys.argv[2])
    elif cmd == "resumen": resumen(sys.argv[2])
