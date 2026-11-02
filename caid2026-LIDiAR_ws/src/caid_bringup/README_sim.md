# Simulación lógica sobre los laberintos del equipo

Prueba la **lógica completa** (navegación + misión + brazo falso) sobre los
laberintos de Gazebo que genera `caid_04_a_world.py`, sin robot y sin física.

| Qué se prueba | Qué no |
|---|---|
| Exploración DFS/Trémaux con islas y bucles, mapa, BFS de vuelta | Física: patinamiento, error de giro, centrado en el pasillo |
| Seguimiento de flechas **que la cámara real puede ver** | Detección de imagen (el detector se prueba con sus propios tests y con la cámara) |
| Estrategia de la misión (primera flecha, cubos en el camino), reintentos, watchdogs | Brazo real, cinemática inversa sobre el cubo |

## Cómo funciona

- `fake_maze` carga el `.world` (`maze_world.py`): paredes, islas, cubos, depósitos
  y flechas en pared, pasados a las coordenadas de `navigation_node`
  (START = (0, 0) afuera, la entrada en (0, 1), rumbo 0 = hacia adentro).
- Con la celda y el rumbo que publica `navigation_node`, simula los ultrasónicos y
  publica en `/perception/arrows` **solo** las flechas que la cámara podría leer:
  dentro del campo visual (46°), a menos de 0,9 m, con incidencia sobre la pared
  de hasta 40° (lo medido con las flechas de PLA) y sin paredes en el medio.
- `sim_judge` (con `judge:=true`) espera DONE / ERROR / timeout, anota el
  resultado en un CSV y cierra el launch.

## Comandos

Un laberinto, con RViz:

```bash
W=$(ros2 pkg prefix caid_navigation)/share/caid_navigation/worlds
ros2 launch caid_bringup sim_mission.launch.xml world:=$W/caid_laberinto_2.world
ros2 topic echo /mission/state --field detail
```

Todos los laberintos, sin RViz, con resultados en `~/caid_sim_resultados.csv`:

```bash
ros2 run caid_bringup sim_batch.sh
FAST=1 ros2 run caid_bringup sim_batch.sh ~/laberintos/*.world   # 4x más rápido
INC=60 ros2 run caid_bringup sim_batch.sh                        # cámara optimista
EXTRA="strategy:=fixed" ros2 run caid_bringup sim_batch.sh       # comparar estrategias
```

Auditoría sin ROS: qué flechas ve la cámara y si alcanzan para llegar a cada cubo.

```bash
ros2 run caid_navigation maze_audit $W/caid_laberinto_2.world
ros2 run caid_navigation maze_audit $W/*.world --incidencia 60
```

Laberintos nuevos con los scripts del compañero, con la grilla final de 40 cm
(38 libre + 2 de pared), cubos sobre columnas de 10 cm y depósitos en el piso.
Con 40 cm, el campo de 4 x 6 m admite hasta 9 columnas x 14 filas:

```bash
mkdir -p ~/laberintos
for s in 11 12 13 14 15; do
  python3 caid_05_generar_laberinto.py --preset media --columnas 9 --filas 13 \
      --semilla $s --salida lab_$s.json
  python3 caid_04_a_world.py --entrada lab_$s.json --ancho 0.38 --espesor 0.02 \
      --altura-chasis 0.10 --depositos-en piso --flechas-auto --inclinacion-max 30 \
      --salida ~/laberintos/lab_$s.world
done
```

(El probador `caid_06_probar_laberinto.py` va a marcar FALLA en "pasillo" y en
los depósitos: tiene fijos 320 mm y bandejas a la altura del cubo.)

## Argumentos de `sim_mission.launch.xml`

| Argumento | Defecto | Qué es |
|---|---|---|
| `world` | (laberinto del código) | `.world` a cargar |
| `cell` | 0.40 | paso de la grilla final (~40 cm entre centros) |
| `incidence`, `range` | 40, 0.9 | modelo de cámara |
| `v`, `w`, `t90`, `settle` | 0.15, 1.2, 1.3, 0.6 | velocidades y tiempos de navegación |
| `strategy` | first_arrow | estrategia de la misión |
| `judge`, `results`, `timeout` | false, ~/caid_sim_resultados.csv, 1800 | modo lote |
| `pick_fail_first` | 0 | PICK que fallan al principio |
