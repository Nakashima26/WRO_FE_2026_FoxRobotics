#!/bin/bash
# uso (desde la raíz del repo): bash src/RASPI/cam/grok_barrido/run.sh <tag>   — corre todas las semillas y deja resultados/<tag>.md
tag=$1; G=$(cd "$(dirname "$0")" && pwd); R=$(cd "$G/../../../.." && pwd); OUT=/tmp/lat; RES=$R/resultados_$tag.md
cd $R/src/RASPI/cam
PY=${FOX_PY:-$R/.venv/bin/python}
t0=$(date +%s)
sed 's/^/1 /' $G/seeds.txt | env TWIN_STOP_M2=1 TWIN_TAPE_ON_FLOOR=1 TWIN_REPLAY_CAL=1 TWIN_TOF_SHORT_K=0.5 TWIN_MOTOR_CURVA_REAL=1 TWIN_CAMERA_FROM_CALIB=1 \
  TWIN_MOTOR_REAL=1 TWIN_VBAT=11.5 TWIN_COST_FIJO=1 TWIN_LENS_CALIB=pure_pursuit/lens_calib.npz \
  TWIN_FW_OVER='{"MOTOR_CURVE_LIVE":"false","PARK_G_GEOM_CW_PLAN":"false"}' TWIN_COST_FIRST=1.95 \
  FOX_PY=$PY LAT_OUT=$OUT TWIN_PI_EXTRA="$(cat $G/pi.json)" xargs -P 7 -L 1 bash -c 'pure_pursuit/twin/tools/latencia/uno.sh '"$tag"' 4.28 5.8 $0 $1'
for o in $OUT/$tag/n1/s*.out; do s=$(basename $o .out); d=${o%.out}
  st=$(grep '^STOP' $o | tail -1); [ -z "$st" ] && st="ERROR $(tail -1 $o)"
  m=$(grep -m1 -E '2a madera|G MADERA 2 od=' $d/fw_debug.log 2>/dev/null); f=$(head -1 $d/field.txt 2>/dev/null)
  echo "$s $st || ${m:-NONE} || $f"
done | sort -V > $RES
echo "FIN $(( $(date +%s) - t0 )) s" >> $RES
echo "$RES"
