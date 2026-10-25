# caid_navigation — Navegación por el laberinto (CAID 2026 · LIDiAR)

Paquete ROS 2 (Python) que mueve al robot Armadillo por el laberinto: explora buscando el cubo de un color siguiendo las flechas, se acerca al cubo para agarrarlo y vuelve a la zona de inicio. Es el **único** nodo que publica `/cmd_vel`.

Incluye un **laberinto simulado** (`fake_maze`) para probar toda la lógica en RViz sin el robot.

---

## Contenido

```
caid_navigation/
├── caid_navigation/
│   ├── navigation_node.py   # el nodo de navegación
│   └── fake_maze.py         # laberinto simulado para pruebas
├── package.xml
└── setup.py

caid_bringup/                # (archivos de la simulación)
├── launch/sim.launch.xml
├── rviz/sim.rviz
└── config/caid_params.yaml  # sección navigation_node
```

---

## Cómo funciona

### Modelo del laberinto

El laberinto se trata como una **grilla de celdas de 32 cm** (el ancho del pasillo). El robot:

1. avanza **de a una celda**,
2. frena en el **centro de la celda**,
3. mira las paredes con los 3 ultrasónicos,
4. decide hacia dónde ir.

- **Celda (0, 0)** = zona de inicio, afuera del laberinto. **(0, 1)** = primera celda adentro.
- **Rumbo** discreto: `0` = hacia adentro del laberinto (+y), `1` = derecha (+x), `2` = atrás, `3` = izquierda.

El **mapa se arma durante la prueba** (no hay mapa precargado, como pide el reglamento) y guarda:
- celdas visitadas,
- pasos abiertos entre celdas vecinas,
- **flechas de todos los colores** con su celda (si buscando el rojo ve una flecha verde, la recuerda para después).

### Algoritmo de decisión (modo EXPLORE)

**Exploración en profundidad (DFS) guiada por señales visuales.** En cada centro de celda:

1. Si hay una **flecha del color buscado** en esta celda y ese lado está abierto → va para ahí.
2. Si no, va a una **celda vecina abierta y no visitada**, en orden `recto > derecha > izquierda`.
3. Si no queda ninguna, va a la **zona sin explorar más cercana** usando **BFS** sobre el mapa conocido.
4. Si no hay nada más por explorar → `EXPLORED_ALL`.

Se detiene sola al **ver el cubo del color buscado** (`TARGET_FOUND`).

Para **volver al inicio** o **ir a una celda**, usa **BFS** sobre el mapa conocido: el camino más corto entre los pasos que ya vio.

### Localización

Sin IMU ni LIDAR, la posición se estima en la grilla:
- **Avance**: pulsos de encoder (`/wheel_ticks`) o tiempo × velocidad. Al recorrer una celda, cambia de celda.
- **Rumbo**: solo 4 valores. Cada giro suma o resta 90°, así el error del giro no se acumula en el mapa.
- **Corrección**: cuando hay pared al frente, frena a una distancia fija y eso lo re-sincroniza con el centro de la celda.

### Control de movimiento

- **Centrado en el pasillo**: control **PD** sobre la diferencia entre el ultrasónico izquierdo y el derecho (con una sola pared, sobre la distancia objetivo a esa pared). Tiene zona muerta para que no oscile.
- **Giros**: a lazo abierto, por pulsos de encoder o por tiempo. El centrado corrige el rumbo después.
- **Frenado progresivo** al acercarse a una pared de frente.

### Flechas

- Vienen de `caid_perception` con **color, dirección** (relativa al robot) y opcionalmente **posición**.
- **Con posición**: se calcula en qué celda está la flecha.
- **Sin posición**: se asigna a la próxima bifurcación (o pared de frente) a la que llegue el robot.

---

## Tópicos

| Tópico | Dir. | Tipo | Uso |
|---|---|---|---|
| `/navigation/command` | entrada | `caid_interfaces/NavCommand` | órdenes de `caid_mission` |
| `/ultrasonic` | entrada | `std_msgs/Float32MultiArray` | `[frontal, izq, der]` en m, de la ESP32 |
| `/wheel_ticks` | entrada | `std_msgs/Int32MultiArray` | pulsos acumulados `[izq, der]`, de la ESP32 |
| `/perception/arrows` | entrada | `caid_interfaces/ArrowDetectionArray` | flechas detectadas |
| `/perception/cube` | entrada | `caid_interfaces/CubeDetection` | cubos detectados (un mensaje por cubo, con `color`) |
| `/cmd_vel` | salida | `geometry_msgs/Twist` | velocidad, publicada **siempre** a 20 Hz (lo necesita el watchdog de la ESP32) |
| `/navigation/status` | salida | `caid_interfaces/NavStatus` | estado, celda y rumbo (10 Hz) |
| TF `map → base_footprint` | salida | — | pose estimada, para ver en RViz |

---

## Órdenes (`NavCommand`)

| `mode` | Nombre | Qué hace | Termina con `state` |
|---|---|---|---|
| 0 | `HOLD` | Se queda quieto | 0 `HOLDING` |
| 1 | `EXPLORE` | Busca el cubo de `target_color` | 11 `TARGET_FOUND` o 9 `EXPLORED_ALL` |
| 2 | `APPROACH` | Se acerca al cubo de `target_color` hasta la distancia de agarre | 7 `APPROACH_DONE` o 8 `APPROACH_FAILED` |
| 3 | `RETURN` | Vuelve a la zona de inicio por el camino más corto conocido | 5 `AT_START` |
| 4 | `GOTO` | Va a la celda `(goal_x, goal_y)` | 6 `AT_GOAL` o 10 `NO_ROUTE` |

Campos adicionales:
- `reset_map: true` → borra el mapa. **Solo al empezar la prueba.**
- `reset_pose: true` → el robot está en el inicio mirando al laberinto; **mantiene el mapa**. Para los viajes 2 y 3.

Al retomar después de `APPROACH` (o de un `HOLD` a mitad de celda), el robot vuelve marcha atrás al centro de la celda antes de seguir, para no perder la cuenta de la grilla.

### Estados (`NavStatus.state`)

| `state` | Nombre | | `state` | Nombre |
|---|---|---|---|---|
| 0 | HOLDING | | 6 | AT_GOAL |
| 1 | EXPLORING | | 7 | APPROACH_DONE |
| 2 | APPROACHING | | 8 | APPROACH_FAILED |
| 3 | RETURNING | | 9 | EXPLORED_ALL |
| 4 | GOING | | 10 | NO_ROUTE |
| 5 | AT_START | | 11 | TARGET_FOUND |

### Secuencia típica (lo que hará `caid_mission`)

| Paso | Orden | Espera |
|---|---|---|
| Arranque | `EXPLORE rojo, reset_map: true` | `TARGET_FOUND` |
| Acercarse | `APPROACH rojo` | `APPROACH_DONE` |
| Agarrar | acción `/pick_place` (PICK) | — |
| Volver | `RETURN` | `AT_START` |
| Depositar | (afuera del laberinto, pendiente) | — |
| Siguiente cubo | `EXPLORE verde, reset_pose: true` | `TARGET_FOUND` |

---

## Parámetros (`caid_params.yaml`)

```yaml
navigation_node:
  ros__parameters:
    rate_hz: 20.0
    odometry: ticks            # ticks | time (time sirve para probar sin encoders)
    maze:
      cell_length: 0.32        # largo de un segmento (verificar en el laberinto real)
      side_wall_max: 0.20      # lateral menor a esto = hay pared
      front_wall_max: 0.22     # frontal menor a esto en el centro de celda = hay pared
      front_stop: 0.07         # distancia a la que frena frente a una pared
      side_target: 0.06        # distancia a la pared cuando hay una sola (medir)
    robot: {wheel_diameter: 0.065, encoder_ppr: 20}
    speed: {linear: 0.15, turn: 1.2, backup: 0.08}
    centering: {kp: 4.0, kd: 0.3, dead_zone: 0.01, max_angular: 1.0}
    turn: {mode: ticks, ticks_90: 6, time_90: 1.3}
    decision: {settle_time: 0.4, preference: [straight, right, left]}
    arrows: {timeout: 4.0, min_confidence: 0.6}
    approach:
      grasp_distance: 0.15     # x del cubo en base_link para que el brazo llegue
      tolerance: 0.01
      kp: 1.0
      max_speed: 0.06
      fresh: 0.5               # una detección más vieja que esto no se usa
      lost_timeout: 2.0
      min_confidence: 0.5
    tf: {publish: true, map_frame: map, base_frame: base_footprint}
```

---

## Simulación (sin robot)

`fake_maze` lee la celda y el rumbo de `/navigation/status` y publica lo que verían los sensores (`/fake_us`, flechas y cubos), más el laberinto para RViz. La pose del robot la publica `navigation_node` como TF, así que RViz muestra exactamente dónde **cree** navigation que está.

### Laberinto de prueba

```
  y
  5   [-2,5]--[-1,5]G--[0,5]    [1,5]--[2,5]
        |                |        |       |
  4   [-2,4]           [0,4]----[1,4]   [2,4]R
        |                          |
  3   [-2,3]--[-1,3]---[0,3]----[1,3]--[2,3]
                |        |                |
  2   [-2,2]--[-1,2]   [0,2]            [2,2]
        |                |                |
  1   [-2,1]           [0,1]            [2,1]B
                         |
  0                    [0,0]  inicio
       x=-2     -1       0        1       2
```

Cubos: R rojo, G verde, B azul. Flechas en las bifurcaciones (0,3), (1,3), (1,4) y (-1,3). Se puede editar al principio de `fake_maze.py` (`PASSAGES`, `ARROWS`, `CUBES`).

### Correrla

**Terminal 1:**
```bash
cd ~/Escritorio/caid2026-LIDiAR/caid2026-LIDiAR_ws
colcon build --symlink-install --packages-select caid_interfaces caid_navigation caid_bringup
source install/setup.bash
ros2 launch caid_bringup sim.launch.xml
```
Abre RViz con el laberinto y el Armadillo en la celda verde. El launch arranca `navigation_node` con odometría y giros por tiempo, y los ultrasónicos remapeados a `/fake_us`.

**Terminal 2** (estado):
```bash
source install/setup.bash
ros2 topic echo /navigation/status --field state
```

**Terminal 3** (órdenes, de a una, esperando el `state` indicado):
```bash
source install/setup.bash

# Rojo
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 1, target_color: red, reset_map: true}"     # → 11
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 2, target_color: red}"                      # → 7
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 3}"                                         # → 5

# Verde
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 1, target_color: green, reset_pose: true}"  # → 11
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 2, target_color: green}"                    # → 7
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 3}"                                         # → 5

# Azul
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 1, target_color: blue, reset_pose: true}"   # → 11
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 2, target_color: blue}"                     # → 7
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 3}"                                         # → 5
```

### Qué tiene que pasar

| Cubo | Recorrido esperado |
|---|---|
| Rojo | En (0,3) **derecha** por la flecha roja, sube por (1,4) y (1,5), frena en (2,4) |
| Verde | En (0,3) **izquierda** por la flecha verde, sube por el oeste, frena en (-1,5) |
| Azul | En (0,3) derecha y en (1,3) **recto** por la flecha azul, baja hasta (2,1) |

Las celdas visitadas quedan en celeste y se mantienen entre viajes. La vuelta usa el camino más corto conocido.

**Prueba extra:** dejar `ARROWS = {}` en `fake_maze.py`. Sin flechas, en (0,3) siempre va a la derecha primero (preferencia), y para el verde tiene que explorar más.

### Con la ESP32 conectada

Si además está corriendo el agente micro-ROS con la ESP32, el `/cmd_vel` de la simulación le llega al firmware real. En el monitor de la ESP32 **no** tiene que aparecer `Sin cmd_vel` mientras el robot simulado se mueve.

> No correr al mismo tiempo `caid.launch.xml` con navigation activado: habría dos `navigation_node` publicando en `/cmd_vel`.

---

## Requisitos para los otros paquetes

**`caid_perception`** tiene que publicar:

| Tópico | Tipo | Detalle |
|---|---|---|
| `/perception/arrows` | `ArrowDetectionArray` | `header.frame_id: base_link`; en cada flecha: `color`, `direction`, `segments`; si se puede, `position` (x hacia adelante) |
| `/perception/cube` | `CubeDetection` | **un mensaje por cubo**, con `color` y `position` en `base_link` |

**`caid_mission`** manda `NavCommand` y reacciona a `NavStatus.state`.

---

## Problemas comunes

| Síntoma | Causa | Solución |
|---|---|---|
| El robot no arranca | No llegó ninguna orden, o está en `HOLD` | Mandar `EXPLORE` con `reset_map: true` |
| Se queda en una celda y no decide | Sin datos de `/ultrasonic` (sin lectura = pared en todos lados) | Revisar que lleguen los ultrasónicos o el remap a `/fake_us` |
| `Giro terminado por timeout` | No llegan `/wheel_ticks` con `turn.mode: ticks` | Usar `turn.mode: time` o revisar los encoders |
| Recorrió todo y no encontró el cubo | Perception no publica el cubo con ese `color` | Revisar `/perception/cube` |
| `La flecha ... apunta a una pared` | La flecha se asignó a una celda equivocada | Publicar `position` en las flechas |
| RViz no muestra el robot | `Fixed Frame` distinto de `map` o falta el TF | Revisar `tf.publish: true` y el Fixed Frame |

---

## Pendientes

- [ ] **Calibrar con el robot real**: `cell_length`, `side_target`, `ticks_90` / `time_90`, `wheel_diameter`, `grasp_distance`
- [ ] Ajuste fino después de cada giro (girar hasta que los dos laterales queden parejos), por la poca resolución del encoder (~15° por pulso en un giro)
- [ ] Usar `segments` de las flechas para anticipar las curvas
- [ ] Navegación **afuera del laberinto**, hasta los depósitos, y dar la vuelta para volver a entrar
- [ ] `caid_mission`: secuencia automática de los 3 cubos
