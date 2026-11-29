"""PARK_TEST_GUIADO sin cable: el mando y los datos pasan por la Pi (ssh raspi5).

  python guiado_wifi.py reset          borra el mando viejo (antes de dar GO)
  python guiado_wifi.py i|d|c|m|z      volante izq / der / centro, marca, cero
  python guiado_wifi.py datos [run]    baja el ACK de la ultima corrida (o orillasNNN) a guiado_<run>.csv
  python guiado_wifi.py resumen [run]  tramos por volante en fase 61: od, giro y ToF al inicio/fin

La Pi agrega ",gsq=<seq>,gsv=<1..5>" al V2 mientras exista /tmp/guiado_cmd; el ESP lo aplica una vez por seq.
Los datos salen del ACK que la Pi ya graba en videos_orillas/<run>_tele.jsonl (od, yaw, srv, tL/tR/tB/tF, pkf).
"""
import os, subprocess, sys, csv

HOST = "raspi5"
AQUI = os.path.dirname(os.path.abspath(__file__))
VID = "~/FoxRobotics/videos_orillas"


def ssh(cmd, inp=None):
    return subprocess.run(["ssh", "-o", "ConnectTimeout=15", HOST, cmd], input=inp, capture_output=True, text=True, timeout=90)


def mando(ch):
    r = ssh("n=$(cat /tmp/guiado_seq 2>/dev/null || echo 0); n=$((n+1)); echo $n > /tmp/guiado_seq; "
            f"echo \"$n {ch}\" > /tmp/guiado_cmd; echo \"$(date +%s.%N) $n {ch}\" >> /tmp/guiado_cmds.log; echo $n")
    print("mando", ch, "seq", r.stdout.strip() or r.stderr.strip())


REMOTO = r'''
import json, sys, glob, os, re
os.chdir(os.path.expanduser("~/FoxRobotics/videos_orillas"))
run = sys.argv[1] if len(sys.argv) > 1 else ""
if not run:
    fs = sorted(glob.glob("orillas*_tele.jsonl"), key=lambda f: int(re.findall(r"\d+", f)[0]))
    run = fs[-1][:-11]
print("#run", run)
for line in open(run + "_tele.jsonl"):
    try: d = json.loads(line)
    except Exception: continue
    a = (d.get("s") or {}).get("ack")
    if not a: continue
    print(",".join(str(x) for x in (d["t"], a.get("pkf"), a.get("od"), a.get("yaw"), a.get("srv"), a.get("tL"), a.get("tR"), a.get("tB"), a.get("tF"), a.get("vel"), a.get("est"))))
'''


def datos(run=""):
    r = ssh(f"python3 - {run}", inp=REMOTO)
    lines = r.stdout.splitlines()
    if not lines:
        sys.exit(r.stderr)
    run = lines[0].split()[1]
    fn = os.path.join(AQUI, f"guiado_{run}.csv")
    with open(fn, "w", newline="") as f:
        f.write("t,pkf,od,yaw,srv,tL,tR,tB,tF,vel,est\n")
        f.write("\n".join(lines[1:]) + "\n")
    cmds = ssh("cat /tmp/guiado_cmds.log 2>/dev/null").stdout
    open(os.path.join(AQUI, f"guiado_{run}_mandos.txt"), "w").write(cmds)
    print(fn, len(lines) - 1, "filas")
    return fn


def resumen(run=""):
    fn = datos(run)
    rows = [r for r in csv.DictReader(open(fn)) if r["pkf"] not in ("", "None")]
    rows = [r for r in rows if float(r["pkf"]) in (60.0, 61.0)]
    if not rows:
        print("sin fases 60/61 en esa corrida"); return
    yaw0 = None; tramo = None
    for r in rows:
        if yaw0 is None and float(r["pkf"]) == 61.0:
            yaw0 = float(r["yaw"]); od0 = float(r["od"])
            print(f"PARADO en madera 2: od {od0:.0f}  tL {r['tL']} tR {r['tR']} tB {r['tB']} tF {r['tF']}")
        if yaw0 is None:
            continue
        key = r["srv"]
        if tramo is None or key != tramo[0]:
            if tramo: _imp(tramo, yaw0, od0)
            tramo = [key, r, r]
        tramo[2] = r
    if tramo: _imp(tramo, yaw0, od0)


def _imp(t, yaw0, od0):
    srv, a, b = t
    f = lambda r, k: float(r[k])
    print(f"servo {srv:>4}: od {f(a,'od')-od0:+6.0f} -> {f(b,'od')-od0:+6.0f} ({f(b,'od')-f(a,'od'):+5.0f} mm)"
          f"  giro {f(a,'yaw')-yaw0:+6.1f} -> {f(b,'yaw')-yaw0:+6.1f}  fin tL {b['tL']} tR {b['tR']} tB {b['tB']} tF {b['tF']}")


if __name__ == "__main__":
    c = sys.argv[1] if len(sys.argv) > 1 else "resumen"
    if c in ("i", "d", "c", "m", "z"): mando(c)
    elif c == "reset": print(ssh("rm -f /tmp/guiado_cmd /tmp/guiado_seq; mv /tmp/guiado_cmds.log /tmp/guiado_cmds.prev 2>/dev/null; echo ok").stdout)
    elif c == "datos": datos(sys.argv[2] if len(sys.argv) > 2 else "")
    elif c == "resumen": resumen(sys.argv[2] if len(sys.argv) > 2 else "")
