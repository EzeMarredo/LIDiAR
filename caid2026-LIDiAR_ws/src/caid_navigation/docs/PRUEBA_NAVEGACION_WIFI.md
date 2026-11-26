# Prueba de navegación autónoma con WiFi común

Guía para probar `navigation_node` en el laberinto de pasillos de 60 cm usando
una red WiFi cualquiera (hotspot del celular, WiFi del lugar) en vez del router
LIDIAR. Con el router cambian solo el nombre de la red y las IPs (sección 2).

**Qué se prueba:** que el robot explore todo el laberinto solo, arme bien el
mapa y vuelva al inicio. Sin cámara: sin cubo que buscar, explora todo y termina
en `EXPLORED_ALL`. Después, con la cámara, flechas y cubos.

> Credenciales: el nombre y la clave de la red van **solo** en
> `esp32_main/sdkconfig` y en `esp32_cam/main/wifi_secrets.h`, que están en
> `.gitignore`. No escribirlos en ningún archivo versionado ni pegarlos en el
> chat. El monitor serie de la ESP32 imprime la clave al conectarse
> (`connected to ap SSID:... password:...`): no compartir esa línea.

---

## 0. Código actualizado

```bash
cd ~/LIDiAR
git checkout percepcion
git pull
cd caid2026-LIDiAR_ws
colcon build --packages-select caid_interfaces caid_navigation caid_bringup caid_camera
source install/setup.bash
export ROS_DOMAIN_ID=77          # el firmware usa el dominio 77 (ya está en el .bashrc de Gian)
```

## 1. La red

Las **tres** cosas en la misma red: la PC, la ESP32 principal y la ESP32-CAM.

- **Tiene que ser de 2,4 GHz.** La ESP32 no tiene radio de 5 GHz. En el hotspot
  del celular: activar "maximizar compatibilidad" (iPhone) o elegir la banda de
  2,4 GHz (Android).
- **Evitar redes con "aislamiento de clientes"** (redes de invitados, la WiFi de
  la facultad): dejan salir a Internet pero bloquean el tráfico entre
  dispositivos, y la ESP32 no llega al agente aunque esté conectada. Si todo
  conecta pero no aparecen los tópicos, es esto: usar el hotspot.
- **Pocas personas en la misma red:** el video de la cámara son ~28 imágenes por
  segundo, y en una red cargada se corta.

La IP de la PC en esa red (la va a necesitar la ESP32 principal):

```bash
hostname -I        # la primera, normalmente 192.168.x.x o 172.20.10.x (hotspot iPhone)
```

## 2. ESP32 principal: red e IP del agente

`sdkconfig` se genera en el primer build y no se versiona. Reemplazar
`NOMBRE_RED`, `CLAVE` e `IP_DE_LA_PC` (sin espacios alrededor del `=`):

```bash
get_idf
cd ~/LIDiAR/caid2026-LIDiAR_esp/esp32_main
idf.py build      # solo si todavía no existe el archivo sdkconfig
sed -i 's/^CONFIG_ESP_WIFI_SSID=.*/CONFIG_ESP_WIFI_SSID="NOMBRE_RED"/; s/^CONFIG_ESP_WIFI_PASSWORD=.*/CONFIG_ESP_WIFI_PASSWORD="CLAVE"/; s/^CONFIG_MICRO_ROS_AGENT_IP=.*/CONFIG_MICRO_ROS_AGENT_IP="IP_DE_LA_PC"/' sdkconfig
grep -E "WIFI_SSID|AGENT_IP" sdkconfig     # verificar (no muestra la clave)
idf.py build && idf.py -p /dev/ttyUSB0 flash monitor
```

Con el robot **quieto** al prender, en el monitor tiene que aparecer la conexión
a la red, después `imu: Calibrado` (si el MPU6050 está conectado) y ningún
`Fallo main.c`. Si dice `Fallo main.c:...` es que el agente todavía no corre:
no pasa nada, se reintenta cuando se lanza el paso 4. Salir del monitor con
`Ctrl+]`.

Si la IP de la PC cambia (otra red, el hotspot da otra), hay que repetir este paso.

## 3. ESP32-CAM (solo para la prueba con cámara)

```bash
cd ~/LIDiAR/caid2026-LIDiAR_esp/esp32_cam/main
cat > wifi_secrets.h << 'EOF'
#define WIFI_SSID     "NOMBRE_RED"
#define WIFI_PASSWORD "CLAVE"
EOF
cd .. && idf.py build && idf.py -p /dev/ttyUSB0 flash monitor
```

En el monitor aparece la IP que le dio la red. Probar desde la PC:

```bash
ping -c 3 lidiar-cam.local      # si no resuelve el nombre, usar la IP del monitor
```

## 4. Lanzar (robot en el inicio, quieto)

**Dónde se pone el robot:** afuera del laberinto, centrado frente a la entrada y
mirando hacia adentro, con su centro **30 cm antes** de la línea de la entrada
(el centro de una celda imaginaria de 60 cm afuera). La navegación cuenta las
celdas desde ahí.

Terminal 1, todo menos cámara, brazo y misión (prueba solo de navegación):

```bash
ros2 launch caid_bringup caid.launch.xml camera:=false perception:=false manipulation:=false mission:=false
```

(Con `agent_docker:=true` el agente corre en Docker. Si da `errno 98`, quedó un
agente viejo: `docker ps` y `docker stop <id>`, o cerrar la otra terminal.)

Terminal 2, verificar que llegan los sensores **antes de mandarlo a explorar**:

```bash
export ROS_DOMAIN_ID=77
ros2 topic hz /ultrasonic                   # ~10 Hz
ros2 topic echo /ultrasonic --once          # [frontal, izquierda, derecha] en metros
ros2 topic echo /imu/yaw --once             # [yaw, giro, estado]: estado 2.0 = OK
```

Con el robot en el centro de una celda del laberinto (no en el inicio, que no
tiene paredes) los laterales con pared tienen que leer **~0,20 m** y los lados
abiertos **más de 0,40**. Si leen 0 o 999999, es el cableado de los
ultrasónicos: no seguir.

## 5. Medir `odom.speed_scale` (obligatorio antes de explorar)

Sin encoders, la navegación sabe cuánto avanzó por **tiempo × velocidad**, y
solo lo corrige cuando ve una pared adelante a menos de 1,3 m. En un pasillo
largo sin pared a la vista (por ejemplo el de la entrada), si el robot anda a
0,85 de lo que se le pide y la navegación cree que anda a 1,0, después de 4
celdas cuenta una de más y el mapa queda corrido. En la simulación de un 7 × 7
con pasillos de 60 cm, sin medir esto se pierde en el primer pasillo; medido, no.

La navegación manda `/cmd_vel` todo el tiempo (ceros si está quieta), así que
para medir se lanza **sin navegación** (Ctrl+C a la terminal 1 y):

```bash
ros2 launch caid_bringup caid.launch.xml camera:=false perception:=false manipulation:=false mission:=false navigation:=false
```

Robot dentro del laberinto, centrado en un pasillo recto, mirando de frente una
pared a **más de 1 m** (el frontal tiene que leer más de 1,0):

```bash
ros2 topic echo --once /ultrasonic          # primer valor = d0
ros2 topic pub -r 20 -t 80 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
ros2 topic echo --once /ultrasonic          # primer valor = d1 (esperar a que frene)
```

80 mensajes a 20 Hz son 4 s, más 0,3 s hasta que el watchdog frena:
**`speed_scale = (d0 − d1) / (0.15 × 4.3)`**. Repetir 3 veces (volviendo a
poner el robot), promediar y cargarlo en el yaml (`odom.speed_scale`), después
`colcon build --packages-select caid_bringup`. Si `d0 − d1` da muy distinto
entre repeticiones, la batería está baja o el robot se desvía y roza.

## 6. Explorar

Lanzar de nuevo con la navegación (el comando de la sección 4).

Terminal 2, mirar el estado:

```bash
ros2 topic echo /navigation/status --field detail
```

Terminal 3, la orden (el robot tiene que estar quieto 2 s antes: el IMU
reestima su sesgo):

```bash
export ROS_DOMAIN_ID=77
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 1, target_color: red, reset_map: true}"
```

**Frenar** en cualquier momento (orden HOLD):

```bash
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 0}"
```

Si algo se descontrola: `Ctrl+C` en la terminal 1. La ESP32 frena sola 0,3 s
después de dejar de recibir comandos (watchdog).

Cuando el estado diga `EXPLORED_ALL`, **volver al inicio**:

```bash
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 3}"
```

**Primero una prueba corta:** dejarlo andar 3 o 4 celdas, frenarlo con HOLD y
mirar que haya quedado centrado. Recién después el laberinto entero.

### Grabar cada prueba (para analizarla después)

En otra terminal, antes de mandar la orden; `Ctrl+C` al terminar:

```bash
mkdir -p ~/pruebas && cd ~/pruebas && ros2 bag record -o explorar_$(date +%H%M) /ultrasonic /imu/yaw /cmd_vel /navigation/status /navigation/command /tf
```

Con la grabación se puede reproducir exactamente qué leyó y qué decidió en cada
celda. Anotar también qué pasó a ojo ("en la celda 3 giró de más", "rozó en la
isla").

## 7. Calibraciones mínimas para la grilla de 60 cm

En `caid2026-LIDiAR_ws/src/caid_bringup/config/caid_params.yaml`, sección
`navigation_node`. Después de cambiar: `colcon build --packages-select caid_bringup`
y relanzar. El detalle de cada una está en
`caid_navigation/README_navegacion_imu.md`.

| Parámetro | Cómo | Valor actual |
|---|---|---|
| `maze.cell_length` | centro a centro de dos pasillos paralelos, con cinta | 0.60 |
| `maze.front_stop` | robot centrado en una celda mirando una pared: lectura del frontal (`/ultrasonic`, primer valor) | 0.20 |
| `maze.side_target` | robot centrado entre dos paredes: promedio de los laterales (se reajusta sola) | 0.20 |
| `odom.speed_scale` | sección 5: la más importante sin encoders | 1.0 (sin medir) |
| `turn.min_speed` | el GIRO mínimo con el que todavía gira en el lugar (teleop) | 0.6 |

Los umbrales `side_wall_max` (0.40) y `front_wall_max` (0.45) están a mitad de
camino entre "pared al lado" (~0,20) y "pared de la celda siguiente" (~0,80):
solo tocarlos si el estado muestra paredes que no existen o al revés.

## 8. Si algo falla

| Síntoma | Causa probable | Qué hacer |
|---|---|---|
| La ESP32 no conecta a la red | red de 5 GHz o clave mal escrita | hotspot en 2,4 GHz; repetir el `sed` del paso 2 |
| Conecta pero no hay tópicos (`ros2 topic list` sin `/ultrasonic`) | IP del agente mal, aislamiento de clientes o `ROS_DOMAIN_ID` | `hostname -I` contra `grep AGENT_IP sdkconfig`; probar con hotspot; `export ROS_DOMAIN_ID=77` |
| En la terminal 1: `Sin datos del IMU (/imu/yaw): giro por tiempo` | `/imu/yaw` no llega o su estado no es 2 | ver el monitor: "MPU6050 no responde" = cables SDA/SCL. Sin IMU gira por tiempo (`turn.time_90`), bastante menos preciso |
| Cuenta una celda de más o de menos en pasillos largos | `odom.speed_scale` o `maze.cell_length` | medirlos (secciones 5 y 7) |
| Ve paredes que no están, o no ve las que están | umbrales o un ultrasónico que falla | `ros2 topic echo /ultrasonic` con el robot quieto en esa celda |
| Gira de más o de menos | `turn.stop_lead`, `turn.min_speed`, signo del IMU | girarlo a mano 90° a la izquierda: el yaw tiene que subir ~+90° |
| Oscila de lado a lado en los pasillos | `centering.k_lateral` alto | bajar de 6 a 4 |
| Después de girar queda corrido hacia una pared | frenó pasado o corto del centro | medir `maze.front_stop` y `odom.stop_lead` |
| Entra en la isla y da vueltas | no debería (la exploración usa el mapa, no "seguir la pared") | grabar la prueba y pasarla |

## 9. Probarlo antes en la PC (sin robot)

El simulador usa la misma navegación y los mismos parámetros (celdas de 60 cm):

```bash
ros2 launch caid_bringup sim_fisico.launch.xml
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 1, target_color: red, reset_map: true}"
```

En RViz la flecha roja es dónde está el robot simulado de verdad y el modelo
dónde cree la navegación que está: si se separan, se perdió.
