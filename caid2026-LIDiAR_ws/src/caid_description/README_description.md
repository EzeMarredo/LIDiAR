# caid_description

Modelo del robot **Armadillo** (equipo LIDiAR, CAID 2026) en URDF/xacro, con un launch para visualizarlo en RViz.

## Para qué sirve

Este paquete describe físicamente al robot para el resto del software: qué partes tiene, cuánto mide cada una, dónde está montada cada cosa y qué se puede mover. No controla ni procesa nada; es el "plano" del robot que consultan los demás paquetes.

| Paquete | Qué necesita del modelo |
|---|---|
| `caid_perception` | Posición e inclinación de la cámara, para pasar el cubo detectado en la imagen a coordenadas del robot |
| `caid_manipulation` | Largos y ejes del brazo, para calcular los ángulos de los servos (cinemática inversa) |
| `caid_navigation` | Posición de cada ultrasónico, para interpretar las distancias |

En vez de que cada nodo tenga sus propias constantes (y se desincronicen), todo sale de un único archivo.

## Uso rápido

```bash
# Dependencias (una sola vez)
sudo apt install ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-robot-state-publisher

# Compilar
cd ~/Escritorio/caid2026-LIDiAR/caid2026-LIDiAR_ws
colcon build --packages-select caid_description --symlink-install
source install/setup.bash

# Visualizar
ros2 launch caid_description display.launch.xml
```

Se abre RViz con el robot y una ventana con sliders para mover el brazo y la pinza.

Para validar el modelo sin abrir RViz (requiere `sudo apt install liburdfdom-tools`):

```bash
xacro src/caid_description/urdf/armadillo.urdf.xacro > /tmp/armadillo.urdf && check_urdf /tmp/armadillo.urdf
```

## Estructura

```
caid_description/
├── urdf/armadillo.urdf.xacro   → modelo del robot
├── launch/display.launch.xml   → visualización para probar
├── rviz/display.rviz           → configuración de RViz
├── meshes/                     → STL del CAD (todavía no usados, ver más abajo)
├── CMakeLists.txt
└── package.xml
```

- Es un paquete `ament_cmake` sin código, solo archivos.
- El `CMakeLists.txt` copia las carpetas a `install/caid_description/share/` al compilar. Ahí es donde las encuentran `$(find-pkg-share ...)` y las rutas `package://`.
- Con `--symlink-install` se crean enlaces en lugar de copias: si editás el xacro, alcanza con relanzar, sin recompilar.

---

## Conceptos

### URDF: el modelo del robot

URDF (*Unified Robot Description Format*) es un XML estándar de ROS que describe un robot como un **árbol de links unidos por joints**.

- **Link:** una parte rígida (chasis, rueda, cámara, eslabón del brazo). Puede tener `<visual>` (cómo se ve), `<collision>` (forma para choques) e `<inertial>` (masa, para simulación).
- **Joint:** la unión entre dos links, padre → hijo. Define **dónde** está el hijo respecto del padre (`<origin xyz rpy>`) y **cómo se mueve**.

| Tipo de joint | Movimiento | Dónde lo usamos |
|---|---|---|
| `fixed` | Ninguno, rígido | Chasis, cámara, ultrasónicos |
| `continuous` | Gira sin límite | Ruedas |
| `revolute` | Gira con límites (rad) | Base, hombro y codo del brazo |
| `prismatic` | Se desliza con límites (m) | Dedos de la pinza |

La pinza usa `mimic`: el dedo derecho copia el movimiento del izquierdo con signo invertido. Así un solo valor (`gripper_joint`) abre o cierra los dos dedos, como en el robot real, donde un servo mueve ambas garras con engranajes.

### Xacro: URDF con variables y funciones

Escribir URDF a mano es repetitivo (las 4 ruedas son iguales y solo cambian de posición). **Xacro** es un preprocesador que agrega:

- **Propiedades (variables):** `<xacro:property name="wheel_r" value="0.033"/>`. Todas las medidas están al principio del archivo; si cambia una, se cambia en un solo lugar.
- **Expresiones:** `${base_h/2}`, `${pi/2}`, `${-wheel_y}`.
- **Macros (funciones):** `<xacro:macro name="wheel">` define una rueda una vez y se "llama" 4 veces con distintos parámetros. Lo mismo para los ultrasónicos y los dedos.

Al lanzar, el comando `xacro` convierte el `.urdf.xacro` en un URDF plano.

### Frames y convenciones

Cada link define un **sistema de coordenadas (frame)**. Seguimos las convenciones de ROS (REP 103 y REP 105):

- **x adelante, y a la izquierda, z arriba.** Metros y radianes.
- **`base_footprint`:** proyección del robot sobre el piso (z = 0). Referencia para navegar en 2D.
- **`base_link`:** el cuerpo del robot, a la altura del eje de las ruedas (`wheel_r`).
- **`camera_link` y `camera_optical_frame`:** `camera_link` sigue la convención de ROS (x adelante). `camera_optical_frame` sigue la de OpenCV (**z adelante, x a la derecha, y abajo**), que es como se interpretan los píxeles de la imagen. Lo que calcule `perception` a partir de la imagen está en el frame óptico.
- **`gripper_tcp`** (*Tool Center Point*): frame vacío en el punto donde agarra la pinza. Es el objetivo de la cinemática inversa: "llevá el TCP hasta el cubo".

Árbol completo:

```
base_footprint
└── base_link (chasis)
    ├── front_left_wheel / front_right_wheel / rear_left_wheel / rear_right_wheel
    ├── us_front_link / us_left_link / us_right_link
    ├── camera_link
    │   └── camera_optical_frame
    └── arm_base_link        (gira en z — GDL 1)
        └── arm_link_1       (hombro, gira en y — GDL 2)
            └── arm_link_2   (codo, gira en y — GDL 3)
                └── gripper_base_link
                    ├── gripper_tcp
                    ├── finger_left   (prismatic)
                    └── finger_right  (mimic)
```

### TF: transformaciones en tiempo real

**TF2** mantiene la posición relativa de todos los frames en cada instante. Permite preguntar, por ejemplo, "¿dónde está este punto visto por la cámara, expresado en `base_link`?", y TF encadena las transformaciones del árbol.

Es la utilidad principal del paquete: si `perception` publica el cubo en `camera_optical_frame`, `manipulation` puede pedirlo directamente en `base_link` o `arm_base_link`, sin trigonometría a mano.

### Nodos del launch

`display.launch.xml` levanta tres nodos:

1. **`robot_state_publisher`:** lee el URDF (parámetro `robot_description`), lo publica en `/robot_description`, escucha `/joint_states` (ángulos actuales de cada articulación) y publica la TF de todo el robot. Los joints `fixed` van una vez a `/tf_static`; los móviles, a `/tf`.
2. **`joint_state_publisher_gui`:** ventana con sliders que publica `/joint_states` de prueba. **En el robot real se reemplaza** por los ángulos que mande el ESP32 (servos y encoders).
3. **`rviz2`:** dibuja el modelo y la TF, con la configuración de `rviz/display.rviz` (Fixed Frame `base_footprint`).

```
URDF (xacro) ──► robot_state_publisher ──► /tf, /tf_static ──► RViz, perception, manipulation...
                        ▲
   /joint_states ───────┘
   (sliders ahora / ESP32 después)
```

### Por qué primitivas y no los STL

Por ahora la geometría visual son **cajas y cilindros**, no los STL de `meshes/`. Al analizar los STL vimos que:

- **Están en milímetros** (ROS usa metros), así que llevarían `scale="0.001 0.001 0.001"`.
- **Cada pieza se exportó suelta, con el origen en su propia esquina.** Las 25 piezas aparecerían superpuestas en el mismo punto.

Lo que importa para el software son las **medidas y la posición de los joints**, no la forma visual. Los STL se pueden agregar después, idealmente re-exportados desde el ensamble (`.SLDASM`) con un archivo por link y el origen en cada articulación. En ese caso solo cambia el `<geometry>` de cada `<visual>`; el árbol y la TF quedan iguales.

---

## ⚠️ No usar `: ` en comentarios del xacro

En los launch XML, ROS interpreta el valor de los parámetros como YAML. Un comentario como `<!-- Frame óptico: z adelante -->` se lee como "clave: valor" y el launch falla con:

```
yaml.safe_load() failed — mapping values are not allowed here
```

Usar ` - ` en lugar de `: ` en los comentarios.

## Pendiente

- [ ] **Medir el robot real** y reemplazar los valores marcados `TODO` en el xacro. Los críticos son `cam_z` y `cam_pitch` (precisión de la visión) y `l1`, `l2`, `l3` (cinemática del brazo).
- [ ] **Integrar en `caid_bringup`:** levantar `robot_state_publisher` desde el launch general, con `/joint_states` publicados por el ESP32 en lugar de los sliders.
- [ ] Opcional: reemplazar las primitivas por STL bien exportados y agregar `<inertial>` si se simula en Gazebo.