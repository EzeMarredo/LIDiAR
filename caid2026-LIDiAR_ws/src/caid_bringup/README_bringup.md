cd ~/Escritorio/caid2026-LIDiAR/caid2026-LIDiAR_ws/src
cat > caid_bringup/README.md << 'EOF'
# caid_bringup

Paquete ROS 2 (CMake) del equipo **LIDiAR** para la **CAID 2026**. Es el paquete de **arranque del sistema**: no tiene nodos propios, sino los archivos que dicen **qué nodos lanzar** y **con qué parámetros**.

---

## 1. Para qué sirve

El sistema tiene muchas piezas: el agente micro-ROS, el modelo del robot y cinco nodos (cámara, percepción, navegación, manipulación y misión). Lanzarlos uno por uno en distintas terminales, cada uno con sus parámetros, es lento y propenso a errores.

`caid_bringup` centraliza eso:

- **`launch/`** → un solo comando levanta todo el sistema.
- **`config/`** → **todos los parámetros de todos los nodos** en un único archivo.
- **`rviz/`** → la vista de RViz para ver el sistema completo.

La idea es que **ajustar el comportamiento del robot sea editar un yaml, no tocar código**.

---

## 2. Estructura

```
caid_bringup/
├── CMakeLists.txt
├── package.xml
├── config/
│   └── caid_params.yaml     ← parámetros de todos los nodos
├── launch/
│   └── caid.launch.xml      ← arranque del sistema completo
└── rviz/                    ← configuración de RViz (vacía por ahora)
```

### `CMakeLists.txt`

Es un paquete `ament_cmake` porque no compila código: solo **instala carpetas** para que ROS las encuentre después en `install/caid_bringup/share/caid_bringup/`.

```cmake
install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME})
```

Si se agrega una carpeta nueva, hay que sumarla acá.

### `package.xml`

Ficha del paquete. Como el launch va a lanzar nodos de otros paquetes, declara a esos paquetes como dependencias de ejecución (`exec_depend`), para que ROS sepa que `caid_bringup` necesita que estén instalados.

---

## 3. `config/caid_params.yaml`

### 3.1 Formato

Los archivos de parámetros de ROS 2 tienen esta estructura:

```yaml
<nombre_del_nodo>:
  ros__parameters:
    parametro: valor
    grupo:
      subparametro: valor      # se lee en el nodo como 'grupo.subparametro'
```

Reglas importantes:

- **El nombre de primer nivel tiene que coincidir con el nombre del nodo** (el que se pasa en `super().__init__('...')`). Si no coincide, ROS **ignora los parámetros sin avisar**.
- `ros__parameters` lleva **dos guiones bajos**.
- Los niveles anidados se convierten en nombres con punto: `geometry: l1: 0.10` se lee como `geometry.l1`.
- Cada nodo es un bloque al mismo nivel (sin indentación):

```yaml
manipulation_node:
  ros__parameters:
    ...

navigation_node:
  ros__parameters:
    ...
```

- **Tipos:** ROS 2 es estricto con los tipos. Si un nodo declara un parámetro como `double` y en el yaml aparece `90` (entero), falla. `caid_manipulation` lo evita usando `dynamic_typing`, pero conviene escribir siempre los decimales (`90.0`) por las dudas.

### 3.2 Bloques actuales

#### `manipulation_node`

Ya está completo. Configura geometría del brazo, calibración de servos, poses, alturas de agarre, tiempos, verificación con cámara y nombres de topics.

```yaml
manipulation_node:
  ros__parameters:
    arm_frame: arm_base_link
    geometry:
      shoulder_height: 0.06
      shoulder_offset: 0.0
      l1: 0.10
      l2: 0.12
    elbow_up: true
    servo:
      base:     {offset_deg: 90.0, sign: 1.0,  min_deg: 0.0, max_deg: 180.0}
      shoulder: {offset_deg: 0.0,  sign: 1.0,  min_deg: 0.0, max_deg: 180.0}
      elbow:    {offset_deg: 0.0,  sign: -1.0, min_deg: 0.0, max_deg: 180.0}
    gripper: {open_deg: 90.0, closed_deg: 30.0, time: 0.6}
    poses:
      home:  [90.0, 150.0, 30.0]
      carry: [90.0, 120.0, 60.0]
      place: [90.0, 100.0, 80.0]
    approach_height: 0.04
    grasp_z_offset: 0.01
    place_height: 0.05
    max_attempts: 2
    motion: {timeout: 3.0, fallback_time: 1.5, tolerance_deg: 3.0, settle_time: 0.3}
    verify:
      enabled: true
      window: 1.0
      roi: [100.0, 150.0, 220.0, 240.0]
      min_confidence: 0.5
    topics: {arm_command: /arm/command, arm_state: /arm/state, cube: /perception/cube}
```

La explicación de cada parámetro está en el README de `caid_manipulation` (sección 6). Los valores de geometría, servos y poses son **de ejemplo** hasta calibrar el brazo real.

#### Resto de los nodos

Pendientes. Cada integrante agrega el bloque de su nodo cuando lo desarrolle: `camera_node`, `perception_node`, `navigation_node`, `mission_node`.

### 3.3 Cómo usarlo

**Con un nodo suelto** (para probar una parte sola):

```bash
ros2 run caid_manipulation manipulation_node --ros-args \
  --params-file src/caid_bringup/config/caid_params.yaml
```

Cada nodo toma solo su bloque e ignora el resto.

**Pisar un parámetro puntual** sin editar el archivo (lo que va con `-p` gana sobre el yaml):

```bash
ros2 run caid_manipulation manipulation_node --ros-args \
  --params-file src/caid_bringup/config/caid_params.yaml -p verify.enabled:=false
```

**Verificar que el nodo leyó el archivo:**

```bash
ros2 param get /manipulation_node geometry.l1      # tiene que dar 0.1
ros2 param dump /manipulation_node                  # todos los parámetros actuales
```

**Cambiar un parámetro con el nodo corriendo:**

```bash
ros2 param set /manipulation_node approach_height 0.05
```

> Ojo: `caid_manipulation` lee los parámetros **al arrancar**, así que un `param set` en caliente no cambia su comportamiento. Para que tome cambios, editar el yaml y reiniciar el nodo.

---

## 4. `launch/caid.launch.xml` (pendiente)

Va a lanzar el sistema completo con un solo comando:

```bash
ros2 launch caid_bringup caid.launch.xml
```

Contenido previsto:

| Qué lanza | Paquete | Para qué |
|---|---|---|
| `micro_ros_agent` | `micro_ros_agent` | Puente WiFi/UDP con la ESP32 principal |
| `robot_state_publisher` | `robot_state_publisher` | Publica el URDF de `caid_description` y el árbol de TF (necesario para que manipulación transforme posiciones de `base_link` a `arm_base_link`) |
| `camera_node` | `caid_camera` | Stream de la ESP32-CAM → `sensor_msgs/Image` |
| `perception_node` | `caid_perception` | Detección de flechas, cubos y depósitos |
| `navigation_node` | `caid_navigation` | Mapa de grilla, exploración y `cmd_vel` |
| `manipulation_node` | `caid_manipulation` | Brazo y pinza (acción `/pick_place`) |
| `mission_node` | `caid_mission` | Máquina de estados |

Todos los nodos ROS reciben el mismo `caid_params.yaml`. Se escribe en **XML** porque es el formato de launch más legible.

Esqueleto de referencia:

```xml
<launch>
  <let name="params" value="$(find-pkg-share caid_bringup)/config/caid_params.yaml"/>

  <node pkg="micro_ros_agent" exec="micro_ros_agent" args="udp4 --port 8888"/>

  <node pkg="robot_state_publisher" exec="robot_state_publisher">
    <param name="robot_description"
           value="$(command 'xacro $(find-pkg-share caid_description)/urdf/armadillo.urdf.xacro')"
           type="str"/>
  </node>

  <node pkg="caid_manipulation" exec="manipulation_node" name="manipulation_node" output="screen">
    <param from="$(var params)"/>
  </node>

  <!-- camera_node, perception_node, navigation_node, mission_node: mismo patrón -->
</launch>
```

> El `name=` del `<node>` tiene que coincidir con el bloque del yaml.

---

## 5. `rviz/` (pendiente)

Configuración guardada de RViz para ver todo junto: imagen de la cámara, detecciones, mapa del laberinto y modelo del robot con su TF. Se arma abriendo RViz con el sistema corriendo, configurando los paneles y guardando con *File → Save Config As* dentro de esta carpeta.

---

## 6. Problemas comunes

| Síntoma | Causa | Solución |
|---|---|---|
| El nodo usa los valores por defecto, no los del yaml | El bloque no se llama igual que el nodo | Revisar nombre de primer nivel (y el `name=` en el launch) |
| `Failed to parse ... yaml` | Indentación mal o tabs | Usar solo espacios; respetar niveles |
| Error de tipo de parámetro (`expected double`) | Entero en el yaml para un parámetro `double` | Escribir `90.0` en vez de `90` |
| El launch no encuentra el yaml | `config/` no está instalado | Revisar `install(DIRECTORY ...)` en `CMakeLists.txt` y recompilar |
| Cambié el yaml y no cambia nada | Se está leyendo la copia de `install/` sin recompilar | Usar `--symlink-install`, o pasar la ruta de `src/` con `--params-file` |

---

## 7. Estado

- [x] `config/caid_params.yaml` con el bloque de `manipulation_node`.
- [ ] Bloques de `camera_node`, `perception_node`, `navigation_node`, `mission_node`.
- [ ] `launch/caid.launch.xml` con el sistema completo.
- [ ] Configuración de RViz.

---

**LIDiAR** — CAID 2026
EOF