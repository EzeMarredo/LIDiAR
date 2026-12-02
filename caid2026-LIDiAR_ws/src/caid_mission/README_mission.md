# caid_mission: la misión completa (CAID 2026, LIDiAR)

`caid_mission` ejecuta **la prueba entera**. Por cada color busca el cubo, se acerca, lo agarra, lo lleva al inicio y lo deposita. Al final vuelve al inicio y se detiene.

No mueve motores ni procesa imágenes: **da órdenes y reacciona a lo que le informan** los otros nodos.

```
                       /mission/start  /mission/stop
                                 │        │
                                 ▼        ▼
 /perception/cube ─────────▶ ┌──────────────────┐ ──/navigation/command──▶ navigation_node
 /perception/deposit ──────▶ │   mission_node   │ ◀──/navigation/status─── (grilla, DFS, PD)
                             │ (máquina de      │
                             │  estados)        │ ──/pick_place (acción)─▶ manipulation_node
                             └──────────────────┘ ◀──resultado──────────── (IK, pinza)
                                      │
                                      └──▶ /mission/state (para ver en vivo / rosbag)
```

---

## 1. Marco teórico

### 1.1 Arquitectura en capas

Los robots autónomos suelen organizarse en tres capas, cada una con su propia escala de tiempo:

| Capa | En el Armadillo | Escala de tiempo | Pregunta que responde |
|---|---|---|---|
| **Reactiva** | ESP32 y `navigation_node` (PD de centrado, giros, frenado ante pared) | 10–50 ms | ¿Cómo me muevo *ahora* sin chocar? |
| **Ejecutiva** | **`caid_mission`** | 0,1–1 s | ¿Qué paso de la tarea toca y si salió bien? |
| **Deliberativa** | Decisión de exploración: DFS/BFS en `navigation_node`, Trémaux en `nav_decision_node` | por bifurcación | ¿Para dónde voy? |

Cada capa resuelve un problema chico y **confía en que las otras hagan el suyo**. La misión no sabe cómo se centra el robot en un pasillo, y navegación no sabe que hay tres cubos. Gracias a esa separación, cada parte se puede desarrollar y testear por separado.

### 1.2 Máquina de estados finita (FSM)

La tarea es una **secuencia con ramas de falla**, así que se modela como una FSM:

- **Estados** (`MissionState`): `IDLE, EXPLORE, APPROACH, GRASP, DELIVER, DEPOSIT, RETURN, DONE, ERROR`.
- **Eventos**: un `NavStatus` terminal (`TARGET_FOUND`, `APPROACH_DONE`…), el resultado de la acción `/pick_place`, una detección de cubo, el paso del tiempo y las órdenes de start y stop del operador.
- **Transiciones con guardas**, es decir, condiciones que tienen que cumplirse para pasar. Por ejemplo, `EXPLORE → APPROACH` solo ocurre si llega `TARGET_FOUND` **y además** el color informado es el que se busca.

```
            ┌──────────── EXPLORED_ALL / timeout: saltear color ───────────┐
            ▼                                                              │
IDLE ─start─▶ EXPLORE ──TARGET_FOUND──▶ APPROACH ──APPROACH_DONE──▶ GRASP ─┤
               ▲  ▲                       │   ▲                       │    │
               │  └──APPROACH_FAILED──────┘   └──PICK falló (reintento)┘    │
               │     (hasta N veces)                                  PICK ok
               │                                                           ▼
               └──── siguiente color ◀── DEPOSIT ◀──AT_START── DELIVER (RETURN a navegación)

 sin colores pendientes ──▶ RETURN ──AT_START──▶ DONE        NO_ROUTE / timeout ──▶ ERROR
```

Una FSM explícita es **auditable**: en cualquier momento se sabe en qué estado está el robot y por qué, y eso queda publicado en `/mission/state`. Además, **es exhaustiva**: cada falla tiene una salida definida, y el robot nunca queda "colgado" esperando algo que no va a llegar.

### 1.3 El problema de los mensajes viejos

`navigation_node` publica `NavStatus` a 10 Hz y **conserva el último estado terminal** hasta que vuelve a decidir. Tomemos este caso:

1. El brazo falla al agarrar, y la misión manda `APPROACH` de nuevo.
2. El primer `NavStatus` que llega todavía dice `APPROACH_DONE`, el del intento anterior.
3. Si la misión lo toma como respuesta, mandaría el PICK sin que el robot se haya reacomodado.

Es un problema de **causalidad**: hay que saber si un mensaje es *consecuencia* de la última orden. Como `NavStatus` no trae un número de orden, la misión acepta un estado terminal solo si se cumplen estas dos condiciones:

- Su `header.stamp` es **posterior** a la orden.
- Además se cumple **alguna** de estas: (a) desde la orden ya se vio un estado "en curso" (`EXPLORING`, `APPROACHING`…); (b) el estado es **distinto** del que había antes de la orden; (c) pasó un tiempo de gracia (`stale_grace`, 1,5 s) sin novedades.

La condición (c) cubre el caso en que navegación responde tan rápido que nunca llega a publicar el estado "en curso". El test `test_stale_filter_unit` reproduce exactamente este caso. Para confirmar que el test realmente lo detecta, se desactivó el filtro a propósito: con el filtro desactivado, ese test y otro más fallan.

### 1.4 Watchdogs y políticas de recuperación

**Ninguna espera es infinita.** Cada estado tiene un **timeout**, que funciona como *watchdog*: si navegación o el brazo no responden, la misión lo detecta y decide qué hacer.

| Falla | Qué hace la misión | Por qué |
|---|---|---|
| `EXPLORED_ALL`: recorrió todo sin ver el cubo | Saltea el color y sigue con el próximo. Al final vuelve a intentarlo una vez más (`retry_skipped`) | Perder un cubo no debe costar los otros dos. Además, el mapa ya está completo y la segunda búsqueda es más rápida |
| `APPROACH_FAILED`: perdió el cubo al acercarse | Vuelve a `EXPLORE` del mismo color, hasta `max_explore_attempts` veces | Casi siempre es un falso positivo o una oclusión: hay que volver a encontrarlo |
| Falla el PICK, o no hay detección después de acercarse | Vuelve a `APPROACH`, hasta `max_grasp_attempts` veces. Después saltea el color | Reacomodarse cambia la vista. Los reintentos tienen un **límite** para no entrar en un lazo infinito |
| Timeout en `DEPOSIT` | Cancela la acción y sigue con el próximo color | El cubo ya está en el inicio: no tiene sentido trabar la prueba |
| `NO_ROUTE` o timeout volviendo | Pasa a `ERROR` y queda quieto (`HOLD`) | Sin camino conocido no hay recuperación automática segura |
| Se acaba el tiempo total (`time_limit`) | Si no lleva un cubo, vuelve al inicio y termina | Volver a tiempo vale más que seguir buscando |

Que los reintentos tengan límite es lo que garantiza que la FSM **siempre termina**, en `DONE` o en `ERROR`.

### 1.5 Antes de agarrar: esperar una detección nueva

`APPROACH_DONE` significa que navegación frenó con el cubo a la distancia de agarre. Antes de mandar el PICK, la misión espera dos cosas:

1. **`grasp_settle`, 0,4 s.** El robot frena, pero la cámara tiene unos 50–100 ms de latencia y la percepción vota sobre varios cuadros. Una detección tomada mientras el robot todavía frenaba describe dónde *estaba* el cubo, no dónde *está*.
2. **Una detección posterior a ese momento** (`cube_fresh`, de 0,5 s como máximo). Su `position` en `base_link` es el objetivo del PICK.

Si en `grasp_wait`, 2 s, no llega ninguna detección, **no agarra a ciegas**: cuenta como un intento fallido y vuelve a acercarse.

### 1.6 Qué cubo buscar: primera flecha y cubos en el camino

El reglamento final no impone orden de entrega, y en las bifurcaciones cada flecha indica con su color el camino hacia el cubo de ese color.

- **`strategy: first_arrow`.** El primer viaje sale sin color fijado (`target_color: ""`, exploración pura) y fija el color de la **primera flecha confirmada** de un color pendiente. Es la heurística del vecino más cercano: seguir el rastro que aparece primero en lugar de explorar a ciegas hasta encontrar uno elegido de antemano.
- **Histéresis.** Una vez fijado, el color se mantiene hasta entregar el cubo aunque aparezcan flechas de otros colores. Así se evita oscilar entre objetivos. Esas flechas no se pierden: navegación guarda en su mapa las de todos los colores, y la misión recuerda qué colores ya vio, así que el viaje siguiente fija directamente ese color.
- **`opportunistic`.** Si mientras explora aparece un cubo de **otro** color pendiente, confirmado (`opp_min_hits` detecciones en `opp_window` s) y cerca (`opp_max_range`), lo agarra, lo entrega y retoma el color fijado. En distancia es un empate: sea X el cubo del camino e Y el objetivo, ignorarlo cuesta S→X→Y→S más un viaje S→X→S, y agarrarlo cuesta S→X→S más S→X→Y→S; los dos suman 3·d(S,X) + d(X,Y) + d(Y,S). Gana en riesgo: el cubo está a la vista ahora, mientras que volver a encontrarlo depende de la odometría, y además asegura puntos si se acaba el tiempo.
- Si el viaje libre recorre todo sin ver flechas ni cubos, se vuelve al orden fijo.

### 1.7 Separar la lógica del nodo (puertos y adaptadores)

- **`mission_logic.py`** es Python puro: recibe eventos con el tiempo como argumento y devuelve una lista de *efectos*, del tipo "publicar esta orden" o "mandar este goal".
- **`mission_node.py`** es el **adaptador ROS**: convierte cada mensaje en un evento y ejecuta cada efecto.

Gracias a esa separación, los **20 tests** recorren la prueba completa contra un mundo falso en **0,05 s**, sin ROS ni hardware. Simulan fallas, retrasos y mensajes viejos. Si un test falla, el error está en la lógica y no en la comunicación.

---

## 2. Archivos

```
caid_mission/
├── caid_mission/
│   ├── mission_logic.py   ← la FSM, sin ROS (eventos → efectos)
│   ├── mission_node.py    ← adaptador ROS: tópicos, acción, parámetros
│   └── fake_arm.py        ← servidor /pick_place falso, para la simulación
├── test/
│   └── test_mission.py    ← 11 tests contra un navegador y un brazo falsos
├── package.xml / setup.py ← dependencias y ejecutables (mission_node, fake_arm)
└── README_mission.md

caid_bringup/launch/sim_mission.launch.xml   ← prueba completa simulada
```

| Archivo | Qué tiene |
|---|---|
| `mission_logic.py` | Clase `Mission` con los eventos `on_start`, `on_stop`, `on_nav_status`, `on_cube`, `on_action_done` y `tick`, que devuelven `Effect`s. `MissionParams` agrupa todos los parámetros. Las constantes tienen los mismos valores que los mensajes. |
| `mission_node.py` | Se suscribe a status, cubos, depósitos y start/stop, y publica `NavCommand` y `MissionState`. Es cliente de `/pick_place`. Arma el `PointStamped` del PICK con la última detección del cubo. |
| `fake_arm.py` | Simula PICK (3 s) y PLACE (2 s), con *feedback* y cancelación. `pick_fail_first: N` hace fallar los primeros N PICK, para ver el reintento. |
| `test_mission.py` | Cubre el camino feliz con 3 cubos, el filtro de status viejos, el cubo perdido, el agarre fallido, el cubo inexistente, el límite de tiempo, el stop, la falta de ruta al inicio y el caso sin detección después de acercarse. |

---

## 3. Interfaces

| Tópico / acción | Dir. | Tipo | Detalle |
|---|---|---|---|
| `/mission/start` | entrada | `std_msgs/Empty` | Arranca, o rearranca desde `IDLE`, `DONE` o `ERROR` |
| `/mission/stop` | entrada | `std_msgs/Empty` | `HOLD` a navegación, cancela el brazo y pasa a `IDLE` |
| `/navigation/status` | entrada | `NavStatus` | Usa `state`, `header.stamp` y `target_color` |
| `/perception/cube` | entrada | `CubeDetection` | Guarda la última detección válida de cada color (`found`, `position_valid`, `confidence`) |
| `/perception/deposit` | entrada | `DepositDetection` | Solo si `deposit.use_detection: true` |
| `/navigation/command` | salida | `NavCommand` | `reset_map` en el primer viaje; `reset_pose` cuando sale del inicio en los viajes 2 y 3 |
| `/pick_place` | cliente | `PickPlace` | PICK con la `position` del cubo (en `base_link`). PLACE con `frame_id` vacío usa la pose fija `poses.place` |
| `/mission/state` | salida | `MissionState` | Se publica en cada cambio y además a 2 Hz |
| `/mission/pending` | salida | `std_msgs/String` | Colores que faltan entregar (`red,blue`), 2 Hz: la navegación sigue flechas de esos colores si no ve las del buscado |

---

## 4. Parámetros

Todos tienen valores por defecto en el código, así que se pueden omitir en `caid_params.yaml`.

```yaml
mission_node:
  ros__parameters:
    order: [red, green, blue]   # orden de búsqueda
    max_explore_attempts: 2
    max_grasp_attempts: 2
    retry_skipped: true
    explore_timeout: 240.0      # s, por estado (0 = sin límite)
    approach_timeout: 30.0
    grasp_timeout: 30.0
    deliver_timeout: 180.0
    deposit_timeout: 20.0
    grasp_settle: 0.4
    grasp_wait: 2.0
    cube_fresh: 0.5
    time_limit: 0.0             # duración de la prueba según el reglamento (0 = sin límite)
    return_margin: 60.0
    stale_grace: 1.5
    cube_min_confidence: 0.5
    deposit: {use_detection: false, fresh: 1.0}
    autostart: false            # true solo en simulación
    autostart_delay: 3.0
```

---

## 5. Probar

**Tests** (sin ROS):
```bash
cd caid2026-LIDiAR_ws/src/caid_mission && python3 -m pytest test/test_mission.py -v
```

**Prueba completa simulada**: se ve en RViz, con el laberinto de `fake_maze`.
```bash
ros2 launch caid_bringup sim_mission.launch.xml                     # todo sale bien
ros2 launch caid_bringup sim_mission.launch.xml pick_fail_first:=1  # primer PICK falla: reintento
ros2 topic echo /mission/state                                       # en otra terminal
```
Tiene que recorrer rojo, verde y azul, cada uno con EXPLORE → APPROACH → GRASP → DELIVER → DEPOSIT, y terminar en `DONE` con `entregados: ['red', 'green', 'blue']`.

**En el robot**: `caid.launch.xml` levanta `mission_node` con `autostart: false`. Para arrancar:
```bash
ros2 topic pub --once /mission/start std_msgs/msg/Empty "{}"
ros2 topic pub --once /mission/stop  std_msgs/msg/Empty "{}"      # parada
```

---

## 6. Pendientes / supuestos a confirmar

- [ ] **Depósitos.** Los canastos están en la zona de inicio. Medir, con el robot parado donde queda al volver (`AT_START`), el punto de cada canasto en `base_link` y cargarlo en `deposit.points.<color>` (decimales: `[0.18, 0.08, 0.06]`). El brazo tiene que alcanzarlo: si no, el PLACE falla y la misión reintenta con la postura fija. Si los canastos quedan fuera de alcance desde una sola pose, hace falta una maniobra por color (pendiente).
- [ ] **`time_limit`.** Cargar la duración de la prueba según el reglamento.
- [ ] **Cómo arranca la prueba.** Si el reglamento pide un botón en el robot, la ESP32 puede publicar `/mission/start`.

## Brazo teleoperado (`arm_mode: manual`)

Todo autónomo (explorar, seguir flechas, acercarse al cubo, volver al inicio) menos
el brazo, que lo maneja un operador desde `nav_monitor` (panel **BRAZO**):

```bash
ros2 launch caid_bringup caid.launch.xml arm_mode:=manual monitor:=true
```

1. Con el cubo a distancia de agarre, el robot se queda quieto y el panel muestra
   "LA MISIÓN ESPERA AL OPERADOR". Se mueve el brazo con los sliders (ACTIVAR, HOME,
   ABRIR / CERRAR la pinza) y se aprieta **✓ LISTO** (agarrado) o **✗ NO PUDE**
   (se acerca de nuevo o saltea el color, como un agarre automático fallido).
2. El robot vuelve solo al inicio y espera de nuevo: dejar el cubo en su canasto y
   **✓ LISTO**. Sigue con el próximo color.

Sin límite de tiempo esperando al operador (`manual_timeout` lo pone). El aviso va
por `/mission/manual_done` (`std_msgs/Bool`); fuera de esos dos momentos se ignora.
`arm_mode: auto` (por defecto) usa `manipulation_node` como siempre.
