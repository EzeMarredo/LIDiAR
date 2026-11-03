#!/usr/bin/env bash
# Corre la misión completa (simulación lógica) en varios laberintos, uno tras otro,
# y junta los resultados en un CSV.
#
#   ros2 run caid_bringup sim_batch.sh                       # los .world que trae caid_navigation
#   ros2 run caid_bringup sim_batch.sh ~/laberintos/*.world  # otros
#
# Variables (opcionales):
#   RES=~/caid_sim_resultados.csv   archivo de resultados (se agrega al final)
#   INC=40                          incidencia máxima de la cámara (grados)
#   TIMEOUT=1800                    segundos por laberinto
#   FAST=1                          4x más rápido (velocidades y tiempos escalados)
#   EXTRA="strategy:=fixed"         argumentos extra para sim_mission.launch.xml
set -u
RES=${RES:-$HOME/caid_sim_resultados.csv}
INC=${INC:-40}
TIMEOUT=${TIMEOUT:-1800}
EXTRA=${EXTRA:-}
SPEED=""
if [ "${FAST:-0}" = "1" ]; then
  SPEED="v:=0.6 w:=4.8 t90:=0.33 settle:=0.2"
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
  ran=$((ran + 1))
  name=$(basename "$w")
  echo "== $name (log en $LOGDIR/$name.log)"
  # shellcheck disable=SC2086
  timeout $((TIMEOUT + 120)) ros2 launch caid_bringup sim_mission.launch.xml \
    world:="$w" rviz:=false judge:=true results:="$RES" timeout:="$TIMEOUT" \
    incidence:="$INC" $SPEED $EXTRA > "$LOGDIR/$name.log" 2>&1
  grep -h "RESULTADO" "$LOGDIR/$name.log" | tail -1 | sed 's/.*RESULTADO/   /'
done

echo
if [ "$ran" -eq 0 ]; then
  echo "No se corrió ningún laberinto."
  exit 1
fi
if [ -f "$RES" ]; then
  echo "Resultados acumulados en $RES:"
  column -s, -t < "$RES"
else
  echo "No se escribió $RES: ninguna corrida llegó al juez. Mirá los logs en $LOGDIR"
  exit 1
fi
