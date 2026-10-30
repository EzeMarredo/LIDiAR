# caid_perception

Detecta **cubos**, **flechas** y **depósitos** en la imagen de la ESP32-CAM y publica qué son y dónde están. Visión clásica con OpenCV: no necesita dataset y se ajusta en minutos en la sede.

El marco teórico completo (modelo de cámara, proyección al piso, por qué cada filtro) está en el doc del equipo "CAID 2026 — Percepción y decisión de navegación: marco teórico".

## Archivos

| Archivo | Qué hace | ¿Usa ROS? |
|---|---|---|
| `colors.py` | Máscaras HSV por color; el rojo es la unión de dos intervalos | No |
| `ground_projection.py` | Píxel → punto del piso (intersección rayo-plano) | No |
| `cubes.py` | Cubos: área, solidez, aspecto y **tamaño físico ~20 mm** | No |
| `arrows.py` | Flechas: dirección y clase de largo, con geometría invariante afín | No |
| `tracking.py` | Filtro temporal: una flecha se confirma con 3 de 5 cuadros | No |
| `deposits.py` | Depósitos por color (versión provisoria) | No |
| `perception_node.py` | Traduce todo lo anterior a topics ROS | Sí |
| `tools/hsv_tuner.py` | Sliders para ajustar colores en la pista | No |
| `tools/calibrate_camera.py` | Calibración de Zhang directo del stream | No |

## Contrato con `caid_camera` (sección 5.4)

Para que percepción funcione, el nodo de cámara tiene que publicar:

| Topic | Tipo | Requisito |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | `bgr8` o `rgb8`; QoS *sensor data* (best effort) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | K y D de la calibración (el YAML que genera `calibrate_camera`) |
| `header.frame_id` | — | **`camera_optical_frame`** (existe en el URDF) |
| `header.stamp` | — | El instante de **captura**, no el de publicación |

Sin `camera_info` (o con K en cero) el nodo funciona igual, pero publica `position_valid = false`.

## Topics que publica

| Topic | Tipo | Contenido |
|---|---|---|
| `/perception/cube` | `CubeDetection` | **Un mensaje por cubo** visto (el más cercano primero), con `color` `"red"/"green"/"blue"` y `position` en `base_link`. Si no hay ninguno, uno con `found=false`. Es lo que consume `navigation_node` |
| `/perception/cubes` | `CubeDetectionArray` | Todos los cubos del cuadro |
| `/perception/arrows` | `ArrowDetectionArray` | Solo flechas **confirmadas** por el filtro temporal |
| `/perception/deposit` | `DepositDetection` | El depósito más grande visible |
| `/perception/debug_image` | `sensor_msgs/Image` | Dibujo de las detecciones (solo si alguien lo mira) |

## Contrato de mensajes (acordado con `caid_navigation`, rama cata)

- Colores como **texto**: `"red" | "green" | "blue"` en `CubeDetection`, `ArrowDetection`,
  `DepositDetection`, igual que `NavCommand.target_color` y `MissionState.target_color`.
- `ArrowDetection.segments`: 1/2/3 si se clasifica el largo; **0 = sin clasificar** (por defecto,
  `arrow.use_length_class: false`, ver flechas reales). `tip_fraction` queda para debug.
- `ArrowDetection.position_valid = false`: la flecha está en la pared; navegación la asigna a la
  próxima bifurcación.
- `CubeDetectionArray` (`/perception/cubes`), `DepositDetection.deposit_id` (1/2/3) y
  `srv/DecideJunction.srv` (decisión topológica alternativa) son agregados.

`caid_manipulation` sigue funcionando igual: solo hay que recompilar.

## Cubos sobre plataforma (pista real, 29/10)

Los cubos están sobre una plataforma aproximadamente a la altura de la cámara.
La intersección rayo-piso no sirve ahí (rayo casi horizontal), así que la
posición se calcula por **tamaño conocido** (`cube.ranging: size`, por defecto):
la altura aparente del cubo (mediana de la altura de cada columna del blob, que
no depende del giro del cubo) fija la distancia sobre el rayo del centro.
Se proyecta un modelo del cubo (aristas cercanas/lejanas, arriba/abajo), así que
vale con la cámara inclinada y a distinta altura que el cubo.

Error esperado: dZ = Z^2 dh / (f S), con f = 751 px y S = 0,02 m:
~6 mm por píxel a 0,3 m, ~35 mm por píxel a 0,75 m. Para el agarre conviene
servo visual en el último tramo (centrar u y avanzar hasta una altura en px).

Parámetros: `cube.platform_height` (cara superior de la plataforma, m, frame
del piso; -1 desactiva) descarta objetos del mismo color fuera de la plataforma.
`cube.ranging: ground` vuelve al modo anterior (cubo en el piso).

## Probar

```bash
cd caid2026-LIDiAR_ws
colcon build --packages-select caid_interfaces caid_perception
source install/setup.bash

# tests de la lógica (imágenes sintéticas, sin cámara)
colcon test --packages-select caid_perception && colcon test-result --verbose

# nodo con los parámetros del equipo
ros2 run caid_perception perception_node --ros-args \
  --params-file install/caid_bringup/share/caid_bringup/config/caid_params.yaml
ros2 run rqt_image_view rqt_image_view /perception/debug_image
```
