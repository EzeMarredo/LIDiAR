#!/usr/bin/env bash
# Monte Carlo: los mismos laberintos con fallas de sensores cada vez peores.
#
#   ros2 run caid_bringup sim_montecarlo.sh ~/laberintos/*.world
#
# Por cada nivel corre sim_batch.sh con SEEDS semillas y al final muestra la tasa
# de éxito y los tiempos por nivel. Variables: SEEDS (por defecto "1 2 3"),
# NIVELES (por defecto "0 1 2 3"), RES, TURBO y las de sim_batch.sh.
#
#   nivel 0  sin fallas
#   nivel 1  leve:  20 % de cuadros sin flecha, 2 % con sentido equivocado,
#                   10 % sin cubo, 1 % de ecos perdidos
#   nivel 2  media: 40 % / 15 % de flechas que nunca se ven / 5 % / 30 % / 3 %
#   nivel 3  dura:  60 % / 30 % / 10 % / 50 % / 5 %, distancia con 10 % de error
set -u
SEEDS=${SEEDS:-"1 2 3"}
NIVELES=${NIVELES:-"0 1 2 3"}
RES=${RES:-$HOME/caid_sim_montecarlo.csv}
LOGBASE=${LOGDIR:-$HOME/caid_sim_logs}
export SEEDS RES

nivel() {
  case "$1" in
    0) echo "" ;;
    1) echo "f_drop:=0.2 f_flip:=0.02 f_cube:=0.1 f_us:=0.01" ;;
    2) echo "f_drop:=0.4 f_blind:=0.15 f_flip:=0.05 f_cube:=0.3 f_us:=0.03" ;;
    3) echo "f_drop:=0.6 f_blind:=0.3 f_flip:=0.1 f_cube:=0.5 f_us:=0.05 f_range:=0.10" ;;
  esac
}

for n in $NIVELES; do
  echo "########## nivel $n: $(nivel "$n")"
  FALLAS="$(nivel "$n")" TAG="nivel $n" LOGDIR="$LOGBASE/nivel$n" "$(dirname "$0")/sim_batch.sh" "$@" \
    | grep --line-buffered -E "^==|^   "
done
echo
ros2 run caid_mission sim_summary "$RES"
