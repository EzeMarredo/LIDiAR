# Simulación lógica sobre los laberintos del equipo

Prueba la **lógica completa** (navegación + misión + brazo falso) sobre los
laberintos de Gazebo que genera `caid_04_a_world.py`, sin robot y sin física.

| Qué se prueba | Qué no |
|---|---|
| Exploración con islas y bucles, mapa, BFS de vuelta | Física: patinamiento, error de giro, centrado en el pasillo |
| Seguimiento de flechas **que la cámara real puede ver**, ubicadas por distancia | Detección de imagen (el detector se prueba con sus propios tests y con la cámara) |
| Estrategia de la misión (primera flecha, cubos en el camino), reintentos, watchdogs | Brazo real, cinemática inversa sobre el cubo |
| Robustez ante fallas de sensores (flechas perdidas o mal leídas, ecos perdidos) | |

## Cómo funciona

- `fake_maze` carga el `.world` (`maze_world.py`): paredes, islas, cubos y
  depósitos, pasados a las coordenadas de `navigation_node` (START = (0, 0)
  afuera, la entrada en (0, 1), rumbo 0 = hacia adentro).
- Flechas (`arrows:=frente`, por defecto): se recolocan **como dice el
  reglamento**, en la pared de enfrente de cada bifurcación del camino más corto
  a cada cubo. Si en esa bifurcación se puede seguir recto (no hay pared de
  enfrente) van en la pared lateral cerrada. `arrows:=world` usa las del `.world`.
- Con la celda y el rumbo que publica `navigation_node`, simula los ultrasónicos y
  publica en `/perception/arrows` **solo** las flechas que la cámara podría leer:
  dentro del campo visual (46°), a menos de 0,9 m, con incidencia sobre la pared
  de hasta 40° (lo medido con las flechas de PLA) y sin paredes en el medio. Cada
  flecha va con su posición en `base_link` (como la mide percepción por el tamaño
  de la punta), con 5 % de error de distancia.
- `sim_clock` (`sim_time:=true`, lo usa `sim_batch.sh` por defecto) acelera el
  reloj de ROS sin cambiar la dinámica: los segundos que se informan son de robot
  real.
- `sim_judge` (con `judge:=true`) espera DONE / ERROR / timeout, anota el
  resultado en un CSV y cierra el launch.

## Comandos

Un laberinto, con RViz (tiempo real):

```bash
W=$(ros2 pkg prefix caid_navigation)/share/caid_navigation/worlds
ros2 launch caid_bringup sim_mission.launch.xml world:=$W/caid_laberinto_2.world
ros2 topic echo /mission/state --field detail
```

Muchos laberintos, sin RViz, reloj x10, resultados en `~/caid_sim_resultados.csv`
y resumen al final (`ros2 run caid_mission sim_summary <csv>` lo vuelve a mostrar):

```bash
ros2 run caid_bringup sim_batch.sh                                   # los del paquete
ros2 run caid_bringup sim_batch.sh ~/laberintos/*.world
FALLAS="f_drop:=0.4 f_blind:=0.15" SEEDS="1 2 3" ros2 run caid_bringup sim_batch.sh
TURBO=0 ros2 run caid_bringup sim_batch.sh                           # reloj real
EXTRA="strategy:=fixed" ros2 run caid_bringup sim_batch.sh           # comparar estrategias
```

Monte Carlo con fallas cada vez peores (niveles 0-3, ver el script):

```bash
ros2 run caid_bringup sim_montecarlo.sh ~/laberintos/*.world
SEEDS="1 2 3 4 5" NIVELES="0 2" ros2 run caid_bringup sim_montecarlo.sh ~/laberintos/*.world
ros2 run caid_mission sim_summary ~/caid_sim_montecarlo.csv --por-laberinto
```

| Falla (`sim.launch.xml`) | Qué simula |
|---|---|
| `f_drop` | la flecha visible no se detecta en un cuadro |
| `f_blind` | fracción de flechas que no se detectan nunca |
| `f_flip` | flecha con otro sentido en un cuadro |
| `f_cube` | el cubo no se detecta en un cuadro |
| `f_us` | un ultrasónico frente a una pared lee "libre" (eco perdido) |
| `f_range` | error relativo de la distancia a la flecha (0.05) |
| `seed` | semilla de las fallas |

Auditoría sin ROS: qué flechas ve la cámara y si alcanzan para llegar a cada cubo.

```bash
ros2 run caid_navigation maze_audit $W/caid_laberinto_2.world --frente
ros2 run caid_navigation maze_audit $W/*.world --incidencia 60
```

## Laberintos nuevos

Con los scripts del compañero (carpeta `$S`), la grilla final de 40 cm (38 libre +
2 de pared), cubos sobre columnas de 10 cm y depósitos en el piso. Con 40 cm, el
campo de 4 x 6 m admite hasta 9 columnas x 14 filas. `generar_laberintos.py`
desactiva el filtro de `caid_05` que exige poder señalizar con flechas
laterales (la regla vieja): sin eso, con muchas islas casi todas las semillas
fallan o terminan en el mismo laberinto.

```bash
G=$(ros2 pkg prefix caid_bringup)/lib/caid_bringup/generar_laberintos.py
python3 $G --scripts $S --salida ~/laberintos --prefijo media --semillas 100 200 300 400 500 \
    -- --preset media --columnas 9 --filas 13
python3 $G --scripts $S --salida ~/laberintos --prefijo alta --semillas 110 210 310 410 510 \
    -- --preset alta --columnas 9 --filas 13
python3 $G --scripts $S --salida ~/laberintos --prefijo islas --semillas 120 220 320 420 520 \
    -- --preset alta --columnas 9 --filas 13 --islas 8 --tam-islas 1x1,1x2,2x1,2x2 --bucles 0.18
```

(El probador `caid_06_probar_laberinto.py` va a marcar FALLA en "pasillo" y en
los depósitos: tiene fijos 320 mm y bandejas a la altura del cubo.)

## Argumentos de `sim_mission.launch.xml`

| Argumento | Defecto | Qué es |
|---|---|---|
| `world` | (laberinto del código) | `.world` a cargar |
| `cell` | 0.40 | paso de la grilla final (~40 cm entre centros) |
| `incidence`, `range` | 40, 0.9 | modelo de cámara |
| `arrows`, `arrow_pos` | frente, true | dónde van las flechas; si se publica su posición |
| `v`, `w`, `t90`, `settle` | 0.15, 1.2, 1.3, 0.6 | velocidades y tiempos de navegación |
| `sim_time`, `scale` | false, 10 | reloj simulado acelerado |
| `f_*`, `seed` | 0, 1 | fallas inyectadas (tabla de arriba) |
| `strategy` | first_arrow | estrategia de la misión |
| `judge`, `results`, `timeout`, `tag` | false, ~/caid_sim_resultados.csv, 1800, - | modo lote |
| `pick_fail_first` | 0 | PICK que fallan al principio |
