#!/usr/bin/env bash
# Corre la misión completa (simulación lógica) en varios laberintos, uno tras otro,
# y junta los resultados en un CSV.
#
#   ros2 run caid_bringup sim_batch.sh                       # los .world que trae caid_navigation
#   ros2 run caid_bringup sim_batch.sh ~/laberintos/*.world  # otros
#
# Variables (opcionales):
#   RES=~/caid_sim_resultados.csv   archivo de resultados (se agrega al final)
#   TURBO=10                        reloj simulado N veces más rápido (0 = reloj real).
#                                   No cambia la dinámica: los segundos del CSV son
#                                   de robot real (0.15 m/s, giro de 1.3 s)
#   SEEDS="1"                       semillas de las fallas (una corrida por semilla)
#   FALLAS=""                       fallas a inyectar, p. ej. "f_drop:=0.3 f_blind:=0.2"
#                                   (ver sim.launch.xml); van al CSV como tag
#   TAG=""                          nombre corto para el CSV en vez de FALLAS
#   INC=40                          incidencia máxima de la cámara (grados)
#   TIMEOUT=1800                    segundos (de robot) por laberinto
#   FAST=1                          modo viejo: velocidades x4 con reloj real
#   EXTRA="strategy:=fixed"         argumentos extra para sim_mission.launch.xml
#
# Ojo: dos simulaciones a la vez en la misma red de ROS se mezclan los tópicos
# (y los resultados no valen). Para correr en paralelo, cada una con su
# ROS_DOMAIN_ID:  ROS_DOMAIN_ID=11 ros2 run caid_bringup sim_batch.sh ...
set -u
RES=${RES:-$HOME/caid_sim_resultados.csv}
INC=${INC:-40}
TIMEOUT=${TIMEOUT:-1800}
EXTRA=${EXTRA:-}
FALLAS=${FALLAS:-}
SEEDS=${SEEDS:-1}
TURBO=${TURBO:-10}
SPEED=""
WALL=$((TIMEOUT + 120))
if [ "${FAST:-0}" = "1" ]; then
  SPEED="v:=0.6 w:=4.8 t90:=0.33 settle:=0.2"
  TURBO=0
fi
if [ "$TURBO" != "0" ]; then
  SPEED="$SPEED sim_time:=true scale:=$TURBO"
  WALL=$((TIMEOUT / TURBO + 120))
fi

if [ $# -gt 0 ]; then
  WORLDS=("$@")
else
  WORLDS=("$(ros2 pkg prefix caid_navigation)"/share/caid_navigation/worlds/*.world)
fi

LOGDIR=${LOGDIR:-$HOME/caid_sim_logs}
mkdir -p "$LOGDIR"
ran=0
for w in "${WORLDS[@]}"; do
  # un patrón que no coincidió con nada llega literal (p. ej. "~/laberintos/*.world")
  if [ ! -f "$w" ]; then
    echo "!! no existe: $w (¿generaste los laberintos? ¿la ruta es correcta?)"
    continue
  fi
  name=$(basename "$w")
  for seed in $SEEDS; do
    ran=$((ran + 1))
    tag="${TAG:-${FALLAS:-sin fallas}}|semilla:$seed"
    log="$LOGDIR/${name}_s$seed.log"
    echo "== $name, semilla $seed ${FALLAS:+($FALLAS) }(log en $log)"
    # shellcheck disable=SC2086
    timeout "$WALL" ros2 launch caid_bringup sim_mission.launch.xml \
      world:="$w" rviz:=false judge:=true results:="$RES" timeout:="$TIMEOUT" \
      incidence:="$INC" seed:="$seed" tag:="$tag" $SPEED $FALLAS $EXTRA > "$log" 2>&1
    grep -h "RESULTADO" "$log" | tail -1 | sed 's/.*RESULTADO/   /'
  done
done

echo
if [ "$ran" -eq 0 ]; then
  echo "No se corrió ningún laberinto."
  exit 1
fi
if [ -f "$RES" ]; then
  echo "Resultados acumulados en $RES:"
  ros2 run caid_mission sim_summary "$RES"
else
  echo "No se escribió $RES: ninguna corrida llegó al juez. Mirá los logs en $LOGDIR"
  exit 1
fi
