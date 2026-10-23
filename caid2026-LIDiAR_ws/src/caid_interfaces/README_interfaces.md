# caid_interfaces

Mensajes, servicios y acciones propios del equipo **LIDiAR** para la **CAID 2026**.

Este paquete es el **idioma común del equipo**: define la estructura exacta de los datos que se intercambian los nodos (perception, navigation, manipulation, mission). No contiene lógica, solo definiciones.

---

## Índice

1. [¿Qué es una interfaz en ROS 2?](#1-qué-es-una-interfaz-en-ros-2)
2. [¿Por qué un paquete aparte?](#2-por-qué-un-paquete-aparte)
3. [Tipos de interfaz: msg, srv, action](#3-tipos-de-interfaz-msg-srv-action)
4. [Qué pasa al compilar](#4-qué-pasa-al-compilar)
5. [Estructura del paquete](#5-estructura-del-paquete)
6. [Mensajes disponibles](#6-mensajes-disponibles)
7. [Convenciones de diseño](#7-convenciones-de-diseño)
8. [Tópicos acordados](#8-tópicos-acordados)
9. [Cómo usarlo desde otro paquete](#9-cómo-usarlo-desde-otro-paquete)
10. [Compilar y probar](#10-compilar-y-probar)
11. [Cómo agregar o modificar una interfaz](#11-cómo-agregar-o-modificar-una-interfaz)
12. [Problemas comunes](#12-problemas-comunes)

---

## 1. ¿Qué es una interfaz en ROS 2?

En ROS 2 los nodos no comparten memoria: se comunican **mandándose mensajes** por tópicos. Para que dos nodos se entiendan, ambos tienen que conocer la estructura exacta del mensaje (qué campos tiene, de qué tipo y en qué orden).

Una **interfaz** es esa definición: un contrato. Quien publica llena los campos y quien se suscribe sabe exactamente qué va a recibir.

ROS ya trae interfaces estándar (`geometry_msgs/Point`, `sensor_msgs/Image`, `sensor_msgs/Range`, …), pero ninguna representa cosas como *"detecté un cubo rojo con esta confianza"* o *"vi una flecha hacia la izquierda"*. Por eso definimos las nuestras.

---

## 2. ¿Por qué un paquete aparte?

- **Desacople:** perception publica `CubeDetection` y mission lo consume. Ninguno depende del código del otro, solo de este paquete.
- **Trabajo en paralelo:** con el contrato definido, cada uno avanza en su nodo sin esperar al resto. Un consumidor se puede probar publicando mensajes falsos a mano (ver [sección 10](#10-compilar-y-probar)).
- **Restricción técnica:** las interfaces se generan con `rosidl`, que requiere un paquete `ament_cmake`. Los paquetes `ament_python` no pueden generarlas, así que siempre conviene tenerlas en un paquete propio.

Todos los paquetes del workspace que usen estos tipos declaran:

```xml
<depend>caid_interfaces</depend>
```

---

## 3. Tipos de interfaz: msg, srv, action

| Carpeta   | Tipo     | Patrón                                              | Cuándo se usa                                         |
|-----------|----------|-----------------------------------------------------|-------------------------------------------------------|
| `msg/`    | Mensaje  | Publicar → suscribir (uno a muchos, continuo)       | Datos que fluyen todo el tiempo: detecciones, estado  |
| `srv/`    | Servicio | Pedido → respuesta (corto, bloqueante)              | Algo puntual y rápido: "reseteá el grafo"             |
| `action/` | Acción   | Objetivo → feedback → resultado (largo, cancelable) | Tareas que tardan: "agarrá el cubo"                   |

Por ahora solo hay mensajes. `srv/` y `action/` tienen un `.gitkeep` para que git conserve las carpetas vacías; se borra cuando se agregue el primer archivo real. Está previsto agregar `Grasp.action` para `caid_manipulation`.

---

## 4. Qué pasa al compilar

Los `.msg` son texto plano y no se ejecutan. Al correr `colcon build`, la herramienta **rosidl** los lee y **genera código automáticamente**:

```
CubeDetection.msg ──► rosidl ──┬──► clase Python   (from caid_interfaces.msg import CubeDetection)
                               ├──► struct C++     (#include "caid_interfaces/msg/cube_detection.hpp")
                               └──► serialización  (para mandarlo por la red vía DDS)
```

Para eso hacen falta estas piezas:

**`CMakeLists.txt`**
- `find_package(rosidl_default_generators REQUIRED)`: la herramienta que genera.
- `find_package(std_msgs ...)` y `find_package(geometry_msgs ...)`: los paquetes cuyos tipos usamos dentro de nuestros mensajes (`Header`, `Point`).
- `rosidl_generate_interfaces(...)`: la lista de archivos a generar, más `DEPENDENCIES`.

**`package.xml`**
- `<buildtool_depend>rosidl_default_generators</buildtool_depend>`: necesario para compilar.
- `<depend>std_msgs</depend>` y `<depend>geometry_msgs</depend>`: tipos externos que usamos.
- `<exec_depend>rosidl_default_runtime</exec_depend>`: necesario en ejecución.
- `<member_of_group>rosidl_interface_packages</member_of_group>`: marca el paquete como paquete de interfaces.

> ⚠️ Cada tipo externo que se use en un `.msg` tiene que estar declarado **en los dos archivos** (`find_package` + `DEPENDENCIES` en CMake, y `<depend>` en `package.xml`). Si falta, el build falla con *"the passed dependency 'X' has not been found"*.

---

## 5. Estructura del paquete

```
caid_interfaces/
├── CMakeLists.txt
├── package.xml
├── README.md
├── msg/
│   ├── CubeDetection.msg
│   ├── ArrowDetection.msg
│   ├── ArrowDetectionArray.msg
│   ├── DepositDetection.msg
│   └── MissionState.msg
├── srv/
│   └── .gitkeep
└── action/
    └── .gitkeep
```

---

## 6. Mensajes disponibles

### `CubeDetection`

Detección del cubo rojo objetivo.

```
std_msgs/Header header

bool found                      # false si no hay cubo en la imagen

int32 u                         # bounding box en píxeles (esquina sup. izq.)
int32 v
int32 width
int32 height

bool position_valid             # false si la proyección al piso no es confiable
geometry_msgs/Point position    # posición en el piso, metros, en header.frame_id

float32 confidence              # 0.0 - 1.0
```

### `ArrowDetection`

Una flecha detectada. No se publica sola: va dentro de `ArrowDetectionArray`.

```
uint8 FORWARD = 0
uint8 LEFT    = 1
uint8 RIGHT   = 2
uint8 BACK    = 3
uint8 UNKNOWN = 255

uint8 direction                 # relativa al robot al momento de la detección
float32 angle                   # ángulo de la flecha en rad

int32 u
int32 v
int32 width
int32 height

bool position_valid
geometry_msgs/Point position    # en el frame del header del array

float32 confidence
```

### `ArrowDetectionArray`

Todas las flechas vistas en un mismo frame de cámara.

```
std_msgs/Header header
caid_interfaces/ArrowDetection[] arrows
```

### `DepositDetection`

Bandeja o zona de depósito.

```
std_msgs/Header header

bool found
int32 u
int32 v
int32 width
int32 height

bool position_valid
geometry_msgs/Point position

float32 confidence
```

### `MissionState`

Estado actual de la máquina de estados de `caid_mission`.

```
uint8 IDLE      = 0
uint8 EXPLORE   = 1
uint8 APPROACH  = 2
uint8 GRASP     = 3
uint8 DELIVER   = 4
uint8 DEPOSIT   = 5
uint8 RETURN    = 6
uint8 DONE      = 7
uint8 ERROR     = 255

std_msgs/Header header
uint8 state
string detail                   # texto libre para debug ("cubo perdido", etc.)
```

---

## 7. Convenciones de diseño

Estas reglas **las tiene que respetar todo el equipo**. Si no, los nodos se entienden mal aunque compilen.

### `header.stamp`: el instante del dato, no el de publicación

En las detecciones se usa **el stamp de la imagen** de la que salió la detección, no `now()`. El procesamiento tarda y el robot se sigue moviendo, así que con el stamp correcto se puede compensar ese retraso.

```python
msg.header = img_msg.header      # ✅
msg.header.stamp = self.get_clock().now().to_msg()   # ❌ para detecciones
```

### `header.frame_id`: `base_link`

Las posiciones (`position`) van en **metros**, en el frame **`base_link`** (relativo al robot):

- **x**: hacia adelante
- **y**: hacia la izquierda
- **z**: 0 (están en el piso)

Si alguien necesita coordenadas globales (por ejemplo, el grafo de navegación), las transforma con TF a `odom`.

### `found`: publicar siempre, aunque no se vea nada

Si no hay detección, se publica igual con `found = false`. Así el consumidor distingue *"no hay cubo"* de *"el nodo de perception se colgó"*: el silencio pasa a significar falla.

### Píxeles y metros por separado

- **Bounding box (`u`, `v`, `width`, `height`)**: lo que el detector sabe con seguridad, en píxeles. Sirve para debug (dibujar el recuadro) y para controles simples tipo "centrar el objeto en la imagen".
- **`position` + `position_valid`**: la posición en el piso, calculada con la calibración de cámara y la proyección.

Son dos etapas distintas. El detector puede funcionar antes de que la proyección esté lista: mientras tanto se manda `position_valid = false` y los demás saben que no deben usar ese punto. Así nadie queda bloqueado.

### `confidence`: el que consume decide

Valor entre 0.0 y 1.0. Perception publica todo lo que detecta con su confianza, y cada consumidor elige su propio umbral (por ejemplo, ignorar flechas por debajo de 0.6).

### Usar las constantes, nunca números sueltos

```python
a.direction = ArrowDetection.LEFT     # ✅
a.direction = 1                       # ❌
```

### Arrays cuando puede haber varios

Puede haber varias flechas en un mismo frame, así que se publican todas juntas en un `ArrowDetectionArray` con un único header (misma imagen, mismo instante). El cubo y el depósito son únicos y no necesitan array.

---

## 8. Tópicos acordados

| Tópico                | Tipo                  | Publica    | Consume                     |
|-----------------------|-----------------------|------------|-----------------------------|
| `/perception/cube`    | `CubeDetection`       | perception | mission, navigation         |
| `/perception/arrows`  | `ArrowDetectionArray` | perception | navigation (Trémaux)        |
| `/perception/deposit` | `DepositDetection`    | perception | mission, navigation         |
| `/mission/state`      | `MissionState`        | mission    | todos (manipulation, logs)  |

---

## 9. Cómo usarlo desde otro paquete

### `package.xml` del paquete que lo usa

```xml
<depend>caid_interfaces</depend>
```

### Python (`ament_python`)

```python
import rclpy
from rclpy.node import Node
from caid_interfaces.msg import CubeDetection, ArrowDetection, ArrowDetectionArray


class Detector(Node):
    def __init__(self):
        super().__init__('detector')
        self.cube_pub = self.create_publisher(CubeDetection, '/perception/cube', 10)
        self.arrows_pub = self.create_publisher(ArrowDetectionArray, '/perception/arrows', 10)

    def publish_cube(self, img_msg, bbox, conf):
        msg = CubeDetection()
        msg.header = img_msg.header
        msg.header.frame_id = 'base_link'
        msg.found = bbox is not None
        if msg.found:
            msg.u, msg.v, msg.width, msg.height = bbox
            msg.confidence = conf
        msg.position_valid = False   # True cuando haya proyección al piso
        self.cube_pub.publish(msg)

    def publish_arrows(self, img_msg, detections):
        arr = ArrowDetectionArray()
        arr.header = img_msg.header
        arr.header.frame_id = 'base_link'
        for d in detections:
            a = ArrowDetection()
            a.direction = ArrowDetection.LEFT
            a.confidence = d.confidence
            arr.arrows.append(a)
        self.arrows_pub.publish(arr)
```

Suscripción:

```python
self.create_subscription(CubeDetection, '/perception/cube', self.on_cube, 10)

def on_cube(self, msg: CubeDetection):
    if not msg.found:
        return
    if msg.position_valid and msg.confidence > 0.6:
        x, y = msg.position.x, msg.position.y
```

### C++ (`ament_cmake`)

`CMakeLists.txt`:

```cmake
find_package(caid_interfaces REQUIRED)
ament_target_dependencies(mi_nodo rclcpp caid_interfaces)
```

Código (el nombre del header pasa de CamelCase a snake_case):

```cpp
#include "caid_interfaces/msg/cube_detection.hpp"
#include "caid_interfaces/msg/arrow_detection_array.hpp"

using caid_interfaces::msg::CubeDetection;
using caid_interfaces::msg::ArrowDetection;

auto sub = create_subscription<CubeDetection>(
  "/perception/cube", 10,
  [this](const CubeDetection::SharedPtr msg) {
    if (msg->found && msg->position_valid) {
      RCLCPP_INFO(get_logger(), "Cubo en (%.2f, %.2f)", msg->position.x, msg->position.y);
    }
  });

// Constantes:
if (arrow.direction == ArrowDetection::LEFT) { /* ... */ }
```

---

## 10. Compilar y probar

Desde la raíz del workspace (`caid2026-LIDiAR_ws`):

```bash
colcon build --packages-select caid_interfaces
source install/setup.bash
```

Ver que se generaron:

```bash
ros2 interface list | grep caid
ros2 interface show caid_interfaces/msg/CubeDetection
```

Publicar un mensaje falso (sirve para probar un consumidor sin tener perception funcionando):

```bash
ros2 topic pub --once /perception/cube caid_interfaces/msg/CubeDetection \
  "{header: {frame_id: base_link}, found: true, position_valid: true, position: {x: 0.4, y: 0.1, z: 0.0}, confidence: 0.9}"
```

Escuchar lo que publica otro nodo:

```bash
ros2 topic echo /perception/cube
ros2 topic hz /perception/arrows
```

---

## 11. Cómo agregar o modificar una interfaz

> 🔴 **Regla de oro: cambiar un mensaje rompe a todos los que lo usan.**
> Antes de agregar, quitar o renombrar un campo, **se avisa al equipo**. Nadie redefine mensajes por su cuenta dentro de su propio paquete.

Pasos para agregar un mensaje nuevo:

1. Crear el archivo en `msg/` (o `srv/`, `action/`) con nombre en **CamelCase**: `MiMensaje.msg`.
2. Agregarlo a `rosidl_generate_interfaces(...)` en `CMakeLists.txt`.
3. Si usa tipos de otro paquete (por ejemplo `sensor_msgs`), agregar ese paquete en:
   - `find_package(sensor_msgs REQUIRED)` y en `DEPENDENCIES` del `CMakeLists.txt`.
   - `<depend>sensor_msgs</depend>` en el `package.xml`.
4. Compilar con `colcon build --packages-select caid_interfaces`.
5. Documentarlo en este README (secciones 6 y 8).
6. Commit + PR. Avisar al equipo para que hagan `git pull` y recompilen.

Reglas de sintaxis útiles:

- Nombres de campos en `snake_case`, constantes en `MAYUSCULAS`.
- Constante: `uint8 NOMBRE = valor`.
- Array de tamaño variable: `tipo[] nombre`.
- Comentarios con `#`.

Ejemplo de acción (`action/Grasp.action`, prevista para manipulation):

```
# Goal
geometry_msgs/Point target       # posición del cubo en base_link
---
# Result
bool success
string message
---
# Feedback
uint8 stage                      # en qué paso de la secuencia está
```

---

## 12. Problemas comunes

| Síntoma | Causa | Solución |
|---|---|---|
| `the passed dependency 'geometry_msgs' has not been found` | Falta `find_package` en CMake o `<depend>` en `package.xml` | Declarar la dependencia en ambos archivos |
| `ros2 interface list` no muestra un mensaje nuevo | Build viejo cacheado o falta `source` | `rm -rf build/caid_interfaces install/caid_interfaces`, recompilar y `source install/setup.bash` |
| `ModuleNotFoundError: No module named 'caid_interfaces'` | No se hizo `source` o no compiló | `source install/setup.bash` en esa terminal |
| El consumidor recibe datos raros después de un `git pull` | Alguien cambió un mensaje y no recompilaste | Recompilar `caid_interfaces` **y** tu paquete |
| `ros2 topic echo` dice que no conoce el tipo | Esa terminal no tiene el workspace sourceado | `source install/setup.bash` |