# CAID 2026 — LIDiAR

Proyecto del equipo **LIDiAR** para la **Competencia de Arquitecturas Inteligentes Distribuidas (CAID 2026)**, organizada por CUDAR, Fundación Fulgor y UTN-FRC.

---

## 1. El desafío

El robot estándar de la competencia, el **Armadillo**, tiene:

- Chasis **4WD** (4 motores DC, control diferencial).
- **Brazo de 3 grados de libertad** con **pinza**.
- **ESP32-CAM** (cámara OV2640).
- **3 sensores ultrasónicos HC-SR04**: frontal, izquierdo y derecho.
- Una **ESP32** principal que controla motores, brazo y sensores.

Competimos en **Categoría A — Autonomía Completa**: una vez iniciada la prueba, nadie puede intervenir. La misión es:

1. Salir de la zona de inicio y entrar al **laberinto**.
2. Detectar con visión las **flechas de colores** pegadas en las paredes e interpretarlas.
3. Recorrer el laberinto sin chocar. Puede tener **islas**, es decir, paredes que no tocan el borde, donde seguir una pared deja al robot dando vueltas.
4. Encontrar los **3 cubos** de 20 mm (rojo, verde y azul) y reconocer su color.
5. Agarrar cada cubo con el brazo y **verificar** que quedó en la pinza.
6. Llevarlo a su depósito: **rojo → 1**, **verde → 2**, **azul → 3**.
7. Volver a la zona de inicio.

### Las flechas

- Todas tienen la misma punta (70 × 50 mm) y el mismo ancho de cuerpo (10 mm), con ±1 mm de tolerancia.
- Lo que cambia es el **largo del cuerpo**, que indica cuántos tramos rectos siguen:
  - **Cerca** (30 mm) → 1 segmento antes de la curva.
  - **Normal** (60 mm) → 2 segmentos.
  - **Lejos** (100 mm) → 3 o más segmentos.
- En las bifurcaciones, el **color** de la flecha indica el camino hacia el objetivo.
- Pueden estar inclinadas hasta **±30°** y cambian de lugar entre fases.

### Restricciones importantes

- **No se permite un mapa precargado**: el robot tiene que interpretar las señales en cada corrida.
- **No se puede modificar el hardware** ni agregar sensores (nada de LiDAR, IMU extra, etc.).
- La única comunicación permitida es la **WiFi** del robot.

---

## 2. Arquitectura

El reglamento exige una arquitectura **distribuida**:

- **Robot = nodo de campo:** sensa y actúa. No piensa.
- **PC = cerebro:** procesa imágenes, decide hacia dónde ir y qué hacer.

```
            ESP32 principal                                PC (ROS 2)
┌───────────────────────────────┐            ┌────────────────────────────────┐
│ ultrasonic ──┐                │            │                                │
│ arm ─────────┼─ microros_app ─┼── WiFi ───▶│ micro_ros_agent ─▶ topics ROS  │
│ motors ◀─────┘                │   UDP      │                                │
│ safety (watchdog + freno)     │            │ caid_perception ─▶ caid_mission│
└───────────────────────────────┘            │        ▲               │       │
                                             │        │               ▼       │
            ESP32-CAM                        │ caid_camera   caid_navigation  │
┌───────────────────────────────┐            │        ▲      caid_manipulation│
│ camera ─▶ stream_server ──────┼── WiFi ───▶│────────┘                       │
└───────────────────────────────┘    HTTP    └────────────────────────────────┘
```

### ¿Por qué dos formas de comunicación?

- **micro-ROS (ESP32 principal):** es ROS 2 adaptado para microcontroladores. La ESP32 publica y se suscribe a topics como cualquier nodo ROS, a través de un **agente** (`micro_ros_agent`) que corre en la PC y hace de puente. Es ideal para mensajes chicos y frecuentes: distancias, velocidades, ángulos de servos.
- **HTTP (ESP32-CAM):** una imagen pesa decenas de KB y micro-ROS no está pensado para eso. La cámara sirve el video como un stream web, y en la PC un nodo lo convierte en mensajes de imagen de ROS.

### Seguridad local

La WiFi tiene cortes y latencia. Por eso la ESP32 tiene sus propios "reflejos", que no dependen de la PC:

- Si deja de recibir comandos por un tiempo, **frena** (watchdog).
- Si el ultrasónico frontal detecta algo muy cerca, **frena** aunque la PC diga que avance.

### Estrategia general: percibir → decidir → actuar

1. **Percibir:** la cámara detecta flechas y cubos; los ultrasónicos miden paredes.
2. **Decidir:** una máquina de estados define qué hacer en cada momento; la navegación decide el próximo movimiento.
3. **Actuar:** la ESP32 mueve motores y brazo.

Para el laberinto con islas, la navegación se basa en un **mapa de grilla construido en vivo**. El robot anota qué celdas visitó y qué paredes vio. Explora siempre hacia celdas **no visitadas** (búsqueda en profundidad, tipo Trémaux), así que nunca queda dando vueltas alrededor de una isla. Las flechas se usan para elegir el camino correcto más rápido. Para volver al inicio o ir a un depósito ya visto, se calcula el **camino más corto** sobre el mapa (BFS).

---

## 3. Organización del repositorio

```
caid2026-LIDiAR/
├── .gitignore
├── README.md
├── caid2026-LIDiAR_esp/          ← todo lo que corre en el ROBOT
│   ├── COLCON_IGNORE
│   ├── esp32_main/               ← ESP32 principal (micro-ROS)
│   └── esp32_cam/                ← ESP32-CAM (video)
└── caid2026-LIDiAR_ws/           ← todo lo que corre en la PC
    └── src/                      ← paquetes ROS 2
```

El proyecto está separado en **dos mundos independientes**:

- **`caid2026-LIDiAR_esp`** → firmware en C, se compila con **ESP-IDF** y se graba en las placas.
- **`caid2026-LIDiAR_ws`** → workspace de **ROS 2 Jazzy**, en Python, corre en la PC.

Se separan porque usan herramientas, lenguajes y compiladores distintos. Así cada parte se desarrolla y prueba por su cuenta.

### Archivos de la raíz

**`.gitignore`**
Le indica a git qué archivos **no** subir al repositorio. Excluye todo lo que se genera automáticamente o que cada uno descarga por su cuenta: compilaciones (`build/`, `install/`, `log/`), configuración generada (`sdkconfig`), componentes descargados (`managed_components/`) y la librería de micro-ROS. Así el repo solo tiene código fuente y queda liviano.

**`README.md`**
Este documento.

---

## 4. Firmware — `caid2026-LIDiAR_esp/`

### Conceptos de ESP-IDF

- Un **proyecto ESP-IDF** es una carpeta con un `CMakeLists.txt` raíz y una carpeta `main/` con el código.
- **`main/`** es el componente principal: ahí está `app_main()`, el equivalente al `main()` de C.
- **`components/`** contiene librerías externas que se compilan junto al proyecto.
- **`sdkconfig.defaults`** tiene la configuración base del chip (WiFi, memoria, FreeRTOS, etc.). ESP-IDF genera a partir de él el `sdkconfig` completo.
- Cada **módulo** está separado en un `.c` (implementación) y un `.h` (declaraciones públicas). Todos los `.h` viven en `main/include/`.

### `COLCON_IGNORE`

Archivo **vacío**. `colcon` (la herramienta que compila ROS 2) busca paquetes recorriendo carpetas, y la librería de micro-ROS trae paquetes ROS adentro, pero para el microcontrolador. Si colcon entrara acá, intentaría compilarlos para la PC y fallaría. Este archivo le dice "salteá esta carpeta".

---

### 4.1 `esp32_main/` — ESP32 principal

Es la placa que **mueve el robot**: controla motores y brazo, lee los ultrasónicos y se comunica con ROS 2 mediante micro-ROS.

**`CMakeLists.txt`** (raíz del proyecto)
Declara el proyecto para ESP-IDF e incluye su sistema de compilación. Es estándar y no se modifica.

**`sdkconfig.defaults`**
Configuración base de la placa:
- **micro-ROS por WiFi**: activa la interfaz de red inalámbrica para micro-ROS.
- **Red WiFi**: la red privada LIDIAR, **sin la clave** (la pone `red/configurar_placas.sh` en archivos que no van a git; ver `red/README_red.md`).
- **Agente micro-ROS**: IP y puerto de la PC donde corre `micro_ros_agent` (192.168.1.10:8888, la IP fija de la PC del robot en la red del router).
- **FreeRTOS a 1000 Hz**: resolución de 1 ms para las tareas (útil para tiempos precisos de motores y sensores).
- **Stack de la tarea principal** ampliado, porque micro-ROS necesita más memoria.

**`components/micro_ros_espidf_component/`**
La librería oficial de **micro-ROS para ESP-IDF** (rama `jazzy`, compatible con ROS 2 Jazzy). Incluye el cliente XRCE-DDS, que habla con el agente, y las librerías `rcl`/`rclc` para crear nodos, publishers y subscribers en C. Su archivo `colcon.meta` define **cuántos publishers y subscribers** se pueden crear como máximo. No está en el repositorio: se clona aparte.

**`main/CMakeLists.txt`**
Registra el componente `main`: lista los `.c` que se compilan e indica que los headers están en `include/`. Cada archivo `.c` nuevo tiene que agregarse acá.

**`main/main.c`**
**Punto de entrada** del firmware. La función `app_main()` se ejecuta al encender la placa e inicializa cada módulo en orden: motores, ultrasónicos, brazo, seguridad y, por último, micro-ROS. Cada módulo va a crear después sus propias tareas de FreeRTOS para correr en paralelo.

**`main/motors.c`** — Tracción
Controla los 4 motores DC del chasis. Como el robot es **4WD con dirección diferencial** (skid-steer), las dos ruedas de cada lado giran juntas; para girar, un lado va más rápido que el otro.
- Genera **PWM** con el periférico LEDC de la ESP32 para regular la velocidad.
- Maneja los pines de dirección del **puente H** para avanzar o retroceder.
- Convierte el comando de ROS **`cmd_vel`** (velocidad lineal `v` y angular `ω`) en velocidades de rueda izquierda y derecha.

**`main/ultrasonic.c`** — Sensores de distancia
Maneja los **3 HC-SR04**. Cada sensor emite un pulso ultrasónico (TRIG) y mide cuánto tarda el eco en volver (ECHO). Ese tiempo, multiplicado por la velocidad del sonido, da la distancia.
- Los dispara **de a uno** (frontal → izquierdo → derecho): si disparan juntos, un sensor puede recibir el eco de otro y medir mal.
- Aplica un **filtro de mediana** para descartar lecturas erróneas.
- Con los laterales se sabe si hay pared o pasillo a cada lado, que es la base para detectar intersecciones y centrarse en el pasillo.

**`main/arm.c`** — Brazo y pinza
Controla los **4 servomotores**: base, hombro, codo y pinza.
- Cada servo se posiciona con una señal PWM de **50 Hz**; el ancho del pulso define el ángulo.
- Mueve los servos con **rampas suaves**, no saltos bruscos, para no tirar el cubo y para evitar picos de corriente que reinicien la placa.
- Recibe desde ROS los ángulos objetivo (calculados por cinemática inversa en la PC) y reporta el estado actual.

**`main/safety.c`** — Seguridad local
Son los "reflejos" del robot, que funcionan aunque se corte la WiFi:
- **Watchdog de comandos:** si no llega un `cmd_vel` en cierto tiempo (por ejemplo 300 ms), detiene los motores. Evita que el robot siga avanzando si la PC se cuelga.
- **Freno por proximidad:** si el ultrasónico frontal mide menos de un umbral, bloquea el avance. Cada choque resta puntos.

**`main/microros_app.c`** — Comunicación con ROS 2
Todo lo relacionado con micro-ROS:
- Se conecta por WiFi/UDP al **agente** en la PC y se reconecta si se pierde la conexión.
- Crea el **nodo** micro-ROS de la placa.
- **Publishers:** distancias de los ultrasónicos y estado del brazo.
- **Subscribers:** `cmd_vel` (va a `motors`) y comandos del brazo (van a `arm`).
- Usa un **executor** de `rclc` que atiende los mensajes entrantes y los timers de publicación.

**`main/include/config.h`**
Configuración central del hardware, en un solo lugar:
- **Pinout** de motores, ultrasónicos y servos (sale del esquemático del Armadillo).
- **Parámetros:** timeout del watchdog, distancia de freno, período de los ultrasónicos.

Si cambia el cableado, solo se toca este archivo.

**`main/include/motors.h`, `ultrasonic.h`, `arm.h`, `safety.h`, `microros_app.h`**
Headers de cada módulo. Declaran las funciones que otros archivos pueden usar (por ejemplo `motors_init()`). La implementación queda escondida en el `.c`.

---

### 4.2 `esp32_cam/` — ESP32-CAM

Es la placa de **visión**: captura imágenes y las envía a la PC. No usa micro-ROS.

**`CMakeLists.txt`** (raíz del proyecto)
Declara el proyecto para ESP-IDF. Es estándar.

**`sdkconfig.defaults`**
Activa la **PSRAM**, una memoria RAM externa de 4 MB que trae la ESP32-CAM. La RAM interna no alcanza para guardar frames de buena resolución, así que la cámara la necesita.

**`main/idf_component.yml`**
Declara las **dependencias externas** del proyecto. Pide `espressif/esp32-camera`, el driver oficial de la cámara. ESP-IDF lo descarga automáticamente la primera vez que se compila y lo guarda en `managed_components/`.

**`main/CMakeLists.txt`**
Registra los `.c` del proyecto y la carpeta `include/`.

**`main/main.c`**
**Punto de entrada.** Conecta a la WiFi, inicializa la cámara y levanta el servidor de video.

**`main/camera.c`** — Driver de la cámara
Configura el sensor **OV2640**:
- **Pines** del módulo AI-Thinker (bus de datos, reloj, I2C de control).
- **Resolución** y **calidad JPEG**: hay que equilibrar detalle (los cubos son chicos) contra cuadros por segundo.
- **Exposición y balance de blancos fijos.** Con ajuste automático, el mismo cubo rojo puede verse de otro tono según la luz, y la detección por color falla.

**`main/stream_server.c`** — Servidor de video
Levanta un servidor HTTP que sirve las imágenes como **stream MJPEG**: una secuencia continua de JPEGs en `http://<ip_de_la_cam>:81/stream`. En la PC, el nodo `caid_camera` se conecta a esa dirección y recibe los frames.

**`main/include/config.h`**
Red WiFi, puerto del stream, resolución y calidad JPEG.

**`main/include/camera.h`, `stream_server.h`**
Headers de cada módulo.

---

## 5. ROS 2 — `caid2026-LIDiAR_ws/`

### Conceptos de ROS 2

- Un **workspace** es la carpeta donde se compilan los paquetes. El código fuente va en `src/`.
- Un **paquete** es la unidad de organización: agrupa nodos, configuraciones o definiciones relacionadas.
- Un **nodo** es un programa que corre de forma independiente.
- Los nodos se comunican por **topics** (publicar/suscribirse), **servicios** (pregunta/respuesta) y **acciones** (tareas largas con progreso).
- Hay dos tipos de paquete:
  - **ament_python:** contiene nodos en Python.
  - **ament_cmake:** para definiciones de mensajes, modelos y launch. Los mensajes propios **tienen** que ir en un paquete CMake.

### Por qué 8 paquetes

Cada paquete tiene **una sola responsabilidad**. Así:
- Cada integrante del equipo trabaja en su paquete sin pisar a los demás.
- Se puede probar cada parte por separado.
- Si algo falla, se sabe dónde buscar.

```
caid2026-LIDiAR_ws/src/
├── caid_interfaces/      ← el "idioma" común: mensajes propios
├── caid_description/     ← el modelo del robot
├── caid_camera/          ← ojos: recibe el video
├── caid_perception/      ← interpreta lo que ve
├── caid_navigation/      ← decide cómo moverse
├── caid_manipulation/    ← controla el brazo
├── caid_mission/         ← el cerebro: decide qué hacer
└── caid_bringup/         ← arranca todo junto
```

---

### 5.1 Estructura de un paquete Python

Los paquetes `caid_camera`, `caid_perception`, `caid_navigation`, `caid_manipulation` y `caid_mission` comparten esta estructura:

```
caid_<nombre>/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/caid_<nombre>
├── caid_<nombre>/
│   ├── __init__.py
│   └── <nombre>_node.py
└── test/
```

**`package.xml`**
La "ficha" del paquete: nombre, versión, descripción, responsable, licencia y, sobre todo, las **dependencias** (por ejemplo `rclpy`). ROS 2 lo usa para saber en qué orden compilar los paquetes y qué necesita cada uno.

**`setup.py`**
Le dice a Python cómo instalar el paquete. Lo más importante es **`entry_points`**, donde se registra cada nodo como ejecutable. Gracias a eso se puede correr `ros2 run caid_mission mission_node`.

**`setup.cfg`**
Indica dónde se instalan los ejecutables para que ROS 2 los encuentre. Es obligatorio y no se modifica.

**`resource/caid_<nombre>`**
Archivo **vacío** que registra el paquete en el índice de ROS 2. Sin él, ROS no "ve" el paquete instalado. No se modifica.

**`caid_<nombre>/__init__.py`**
Marca la carpeta como módulo de Python, lo que permite importar archivos entre sí dentro del paquete.

**`caid_<nombre>/<nombre>_node.py`**
El **nodo**: acá va la lógica. Hoy es un stub que solo imprime un mensaje. Se pueden agregar más archivos `.py` al lado, por ejemplo para separar algoritmos del nodo ROS.

**`test/`**
Tests automáticos que genera ROS 2. No prueban la lógica del código, sino el **estilo**:
- `test_flake8.py` → que el código siga PEP 8 (espacios, largo de línea, imports).
- `test_pep257.py` → que las funciones tengan docstrings bien formados.
- `test_copyright.py` → que cada archivo tenga encabezado de licencia (desactivado por defecto).

Solo se ejecutan si se piden explícitamente; no afectan la compilación.

---

### 5.2 `caid_interfaces/` — Mensajes propios

Define los **tipos de mensaje** que se pasan los nodos y que no existen en ROS 2 estándar. Es el "idioma común" del sistema: si percepción detecta una flecha, tiene que haber un mensaje que diga qué color, qué dirección y qué largo tiene.

**`CMakeLists.txt`**
Usa `rosidl_generate_interfaces` para **generar código** a partir de los `.msg`. ROS 2 crea automáticamente las clases en Python y C++ que después usan los nodos. Cada mensaje nuevo se agrega a la lista.

**`package.xml`**
Declara las dependencias de generación de interfaces y marca el paquete como **paquete de interfaces** (`rosidl_interface_packages`).

**`msg/MissionState.msg`**
Mensaje con el **estado de la misión**: un encabezado con tiempo, el estado actual y un detalle. Hoy funciona como placeholder (un paquete de interfaces vacío no compila), pero va a servir para publicar en qué etapa está el robot.

Mensajes previstos:
- **`Arrow.msg`** → flecha detectada: color, dirección (izquierda/recto/derecha), largo (1/2/3), inclinación y confianza.
- **`Cube.msg`** → cubo detectado: color, posición en la imagen, posición estimada respecto al robot y confianza.

**`srv/`** — Para **servicios** (pregunta → respuesta). Vacía por ahora.

**`action/`** — Para **acciones** (tareas largas con progreso). Prevista: `PickPlace.action` para "agarrá el cubo rojo", con feedback de en qué etapa está.

---

### 5.3 `caid_description/` — Modelo del robot

Describe **físicamente** al robot para ROS.

**`urdf/armadillo.urdf.xacro`**
Modelo del robot en formato **URDF** (con macros **xacro** para no repetir código). Define:
- **Links:** las partes rígidas (chasis, ruedas, segmentos del brazo, pinza, cámara).
- **Joints:** cómo se conectan y se mueven (fijas, giratorias).

A partir de esto, ROS genera el árbol de **TF**, que es la posición relativa de cada parte. Sirve, por ejemplo, para convertir "el cubo está en este píxel de la cámara" a "el cubo está a X cm delante de la pinza". Hoy solo tiene `base_link`; hay que completarlo con las medidas reales del Armadillo.

**`launch/display.launch.xml`**
Abre el modelo en **RViz** con un panel de sliders para mover cada articulación. Sirve para verificar que el URDF esté bien antes de usarlo en el sistema completo.

**`rviz/`** — Configuración guardada de RViz (vacía por ahora).

**`meshes/`** — Modelos 3D (STL) de las piezas, para que en RViz se vea el robot real en vez de cajas (vacía por ahora).

**`CMakeLists.txt`**
Instala las carpetas `urdf/`, `launch/`, `rviz/` y `meshes/` para que los demás paquetes las encuentren.

---

### 5.4 `caid_camera/` — Recepción de video

**`camera_node.py`**
Se conecta al **stream de la ESP32-CAM** y convierte cada frame en un mensaje ROS `sensor_msgs/Image`. También publica `sensor_msgs/CameraInfo` con los **parámetros de calibración** de la cámara (distancia focal, centro óptico, distorsión), obtenidos con el **método de Zhang**. Con la calibración se puede corregir la distorsión del lente y estimar distancias reales a partir de la imagen.

---

### 5.5 `caid_perception/` — Visión

**`perception_node.py`**
Recibe las imágenes y **detecta**:
- **Flechas:**
  - Segmenta por color (HSV) y busca contornos con forma de flecha.
  - Calcula hacia dónde apunta la punta → dirección.
  - Mide la relación largo/ancho → cuántos segmentos siguen. Esa relación no depende de la distancia a la que esté la flecha.
  - Tolera inclinación de ±30° y confirma la detección en varios frames antes de publicarla.
- **Cubos:** segmenta rojo, verde y azul, filtra por tamaño y forma, y publica color y posición.

Se puede arrancar con visión clásica (OpenCV) y, como mejora, entrenar una red neuronal (por ejemplo YOLO) con imágenes de la pista.

---

### 5.6 `caid_navigation/` — Navegación

**`navigation_node.py`**
Decide **cómo moverse** por el laberinto:
- **Mapa de grilla en vivo:** registra qué celdas visitó y dónde hay paredes, según los ultrasónicos.
- **Exploración (DFS / Trémaux):** siempre prioriza celdas no visitadas, así no queda atrapado alrededor de islas.
- **Flechas:** si hay una flecha del color del cubo buscado, sigue su dirección.
- **Camino más corto (BFS):** para volver al inicio o ir a un depósito ya conocido.
- **Control de bajo nivel:** mantenerse centrado en el pasillo (con los ultrasónicos laterales), avanzar una celda y girar 90°.

Publica `cmd_vel` hacia la ESP32.

---

### 5.7 `caid_manipulation/` — Brazo y pinza

**`manipulation_node.py`**
Controla la **secuencia de agarre y depósito**:
- **Cinemática inversa:** dada la posición del cubo, calcula los ángulos de base, hombro y codo para alcanzarlo.
- **Agarre:** posicionar → bajar → cerrar pinza → levantar.
- **Verificación:** confirma con la cámara que el cubo quedó en la pinza; si no, reintenta.
- **Depósito:** bajar sobre el recipiente y abrir la pinza.

Envía los ángulos a la ESP32, que mueve los servos.

---

### 5.8 `caid_mission/` — Máquina de estados

**`mission_node.py`**
Es el **cerebro**: coordina a todos los demás nodos con una **máquina de estados** (FSM):

```
INICIO → EXPLORAR ──(ve cubo)──▶ ACERCARSE → AGARRAR → VERIFICAR
            ▲                                              │
            │                                              ▼
         (quedan                                    IR AL DEPÓSITO
          cubos)                                           │
            │                                              ▼
            └──────────────── DEPOSITAR ◀──────────────────┘
                                  │
                           (3 entregados)
                                  ▼
                           VOLVER AL INICIO → FIN
```

- Cada estado tiene un **tiempo máximo**: si se traba, pasa a un comportamiento de recuperación.
- Publica el estado actual, lo que sirve para depurar y para mostrar al jurado.

---

### 5.9 `caid_bringup/` — Arranque del sistema

**`launch/caid.launch.xml`**
Lanza **todo el sistema** con un solo comando:
- `micro_ros_agent` → el puente con la ESP32.
- `robot_state_publisher` → publica el modelo y las TF del robot.
- Los 5 nodos: cámara, percepción, navegación, manipulación y misión.

Está escrito en XML, el formato de launch más legible.

**`config/caid_params.yaml`**
**Todos los parámetros** de todos los nodos en un solo archivo: velocidades, umbrales de distancia, rangos de color, medidas del laberinto, etc. Permite ajustar el comportamiento sin tocar código.

**`rviz/`**
Configuración de RViz para ver el sistema completo: imagen de la cámara, detecciones, mapa del laberinto y modelo del robot (vacía por ahora).

**`CMakeLists.txt`**
Instala `launch/`, `config/` y `rviz/`.

---

## 6. Archivos que no están en el repositorio

Algunos archivos se **generan** al compilar o se **descargan** aparte, por eso no se suben:

| Qué | Qué es | Por qué no se sube |
|---|---|---|
| `build/`, `install/`, `log/` | Resultado de compilar | Se regeneran; pesan mucho |
| `sdkconfig` | Configuración completa de la ESP32 | Se genera desde `sdkconfig.defaults` en cada máquina |
| `managed_components/` | Driver de la cámara descargado | ESP-IDF lo baja solo |
| `micro_ros_espidf_component/` | Librería de micro-ROS | Se clona desde su repositorio oficial |

---

## 7. Estado actual

**Estructura base completa.** Todos los proyectos compilan, pero el código es todavía **esqueleto**: cada módulo C solo inicializa y loguea, y cada nodo Python solo imprime un mensaje. La lógica de cada parte se va a desarrollar en las ramas de cada integrante y se integra en `main`.

---

**LIDiAR** — CAID 2026
