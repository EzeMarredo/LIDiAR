# Pruebas del Armadillo en el laberinto

Guía paso a paso para probar el robot en el laberinto de pasillos de 60 cm, de
lo más simple a lo más completo. **Cada prueba depende de las anteriores**: si
una falla, se arregla antes de pasar a la siguiente. Si se prueba todo junto y
falla, no se sabe si fue la red, un sensor, la navegación o la cámara.

| # | Prueba | Qué se valida | Tiempo aprox. |
|---|---|---|---|
| 0 | Preparación | código, red, flasheo de las dos placas | 30 min |
| 1 | Teleoperado | motores, ultrasónicos, IMU, encoders, brazo, video | 20 min |
| 2 | Percepción | cubos y flechas detectados a distintas distancias | 20 min |
| 3 | Calibración | medidas del robot para la navegación | 20 min |
| 4 | Navegación sin cámara | explorar el laberinto solo y volver | 30 min |
| 5 | Navegación con flechas | que siga las flechas en los cruces | 20 min |
| 6 | Misión completa | buscar el cubo, agarrarlo, traerlo | 30 min |

**Material:** batería cargada (con batería baja los motores rinden menos y la
calibración no vale), cinta métrica, una hoja blanca, los cubos y las flechas,
un celular para el hotspot.

> **Credenciales:** el nombre y la clave de la red van **solo** en
> `esp32_main/sdkconfig` y en `esp32_cam/main/wifi_secrets.h` (los dos en
> `.gitignore`). No escribirlos en archivos versionados ni pegarlos en chats.
> El monitor de la ESP32 imprime la clave al conectarse
> (`connected to ap SSID:... password:...`): no compartir esa línea.

---

## 0. Preparación

### 0.1 Código

```bash
cd ~/LIDiAR
git checkout percepcion
git pull
cd caid2026-LIDiAR_ws
colcon build
source install/setup.bash
export ROS_DOMAIN_ID=77          # el firmware usa el dominio 77
```

Hacer `source install/setup.bash` y `export ROS_DOMAIN_ID=77` en **cada
terminal nueva** (o agregarlos al `~/.bashrc`).

### 0.2 La red WiFi

Las **tres** cosas en la misma red: la PC, la ESP32 principal y la ESP32-CAM.

- **Tiene que ser de 2,4 GHz:** la ESP32 no tiene radio de 5 GHz. En el
  hotspot: "maximizar compatibilidad" (iPhone) o banda de 2,4 GHz (Android).
- **Nada de redes con aislamiento de clientes** (redes de invitados, la WiFi de
  la facultad): dejan salir a Internet pero bloquean el tráfico entre
  dispositivos. Síntoma: la ESP32 se conecta pero nunca aparecen sus tópicos.
- **Poca gente conectada:** el video son ~28 imágenes por segundo.

La IP de la PC en esa red (la necesita la ESP32 principal para llegar al agente):

```bash
hostname -I        # la primera; ej. 192.168.x.x, o 172.20.10.x en hotspot de iPhone
```

Si la PC cambia de red, la IP cambia y hay que reflashear la ESP32 principal.

### 0.3 ESP32 principal

Con el robot **quieto y en el piso** al prender (el IMU se calibra el primer
segundo). Reemplazar `NOMBRE_RED`, `CLAVE` e `IP_DE_LA_PC`:

```bash
get_idf
cd ~/LIDiAR/caid2026-LIDiAR_esp/esp32_main
idf.py build      # solo la primera vez: genera el archivo sdkconfig
sed -i 's/^CONFIG_ESP_WIFI_SSID=.*/CONFIG_ESP_WIFI_SSID="NOMBRE_RED"/; s/^CONFIG_ESP_WIFI_PASSWORD=.*/CONFIG_ESP_WIFI_PASSWORD="CLAVE"/; s/^CONFIG_MICRO_ROS_AGENT_IP=.*/CONFIG_MICRO_ROS_AGENT_IP="IP_DE_LA_PC"/' sdkconfig
grep -E "WIFI_SSID|AGENT_IP" sdkconfig     # verificar (no muestra la clave)
idf.py build && idf.py -p /dev/ttyUSB0 flash monitor
```

En el monitor tiene que aparecer:

```
imu: bias giroscopo [deg/s]: ...
imu: vertical en ejes del chip: ... -> eje vertical ...
imu: IMU lista
```

y la conexión a la red. `Fallo main.c:...` mientras el agente no corre es
normal (reintenta). Salir del monitor con `Ctrl+]`.

### 0.4 ESP32-CAM

```bash
cd ~/LIDiAR/caid2026-LIDiAR_esp/esp32_cam/main
cat > wifi_secrets.h << 'EOF'
#define WIFI_SSID     "NOMBRE_RED"
#define WIFI_PASSWORD "CLAVE"
EOF
cd .. && idf.py build && idf.py -p /dev/ttyUSB0 flash monitor
```

Anotar la IP que muestra el monitor. Desde la PC:

```bash
ping -c 3 lidiar-cam.local
```

Si el nombre no resuelve (pasa en algunos hotspots), en todos los comandos de
abajo agregar `cam_host:=<IP de la cámara>`.

---

## 1. Teleoperado: todo el hardware

```bash
ros2 launch caid_bringup teleop.launch.xml
```

(Con la cámara por IP: `ros2 launch caid_bringup teleop.launch.xml cam_host:=192.168.x.x`.
Si da `errno 98`, quedó un agente viejo corriendo: cerrarlo.)

Se abre el panel. Verificar **cada fila** antes de seguir:

| Qué | Cómo | Tiene que dar |
|---|---|---|
| Conexión | en otra terminal: `ros2 topic list` | `/ultrasonic`, `/imu`, `/wheel_ticks`, `/arm/state`, `/camera/...` |
| Motores | adelante, atrás, giro izquierda, giro derecha desde el panel | se mueve hacia donde se pide; si gira al revés, cables de un motor invertidos |
| Ultrasónicos | robot centrado en un pasillo, después con una pared a 20 cm adelante | laterales con pared ~20 cm, sin pared más de 40; frontal 20 cm ±1 |
| IMU: signo | botón YAW = 0, girar el robot **a mano** 90° a la izquierda | yaw ~ +90° (si da -90: `IMU_YAW_SIGN -1.0f` en `config.h` y reflashear) |
| IMU: deriva | robot quieto 1 minuto | el yaw no se mueve más de 1° |
| IMU: giro | girar 360° a mano y volver a la marca | vuelve a ~0° (±3°) |
| Encoders | avanzar un poco | los 4 valores de ticks suben |
| Brazo | habilitar, mover base, hombro, codo, pinza | cada servo va a donde se pide, sin temblar |
| Video | mirar el panel | imagen fluida; con `camera:=true` (por defecto) el panel la toma de ROS |

```bash
ros2 topic hz /ultrasonic          # ~10 Hz
ros2 topic hz /imu                 # ~20 Hz
ros2 topic hz /camera/image_raw/compressed   # 20-28 Hz
```

Si un ultrasónico da 0 o 999999 fijo, es cableado (eco que no llega o con
ruido): no seguir hasta arreglarlo, la navegación depende de los tres.

---

## 2. Percepción: cubos y flechas

Con el mismo launch de teleop corriendo (incluye cámara y percepción), y el
visor de detecciones:

```bash
ros2 launch caid_bringup teleop.launch.xml rqt:=true
```

En `rqt` se ven las detecciones **crudas**, cuadro por cuadro: algún destello
suelto es normal. Lo que usan la navegación y la misión son los tópicos, que
filtran en el tiempo (una flecha se confirma con 3 de 5 cuadros).

**Cubos** (sobre su plataforma de 10 cm, como en la competencia):

```bash
ros2 topic echo /perception/cube
```

Poner cada color a 20, 40 y 60 cm adelante del robot. Tiene que salir
`found: true`, el color correcto y `position.x` parecida a la distancia real.

**Flechas:**

```bash
ros2 topic echo /perception/arrows
```

Cada sentido (adelante, izquierda, derecha) a 30, 60 y 90 cm, derecha y un poco
inclinada. Después acercar el robot despacio con el panel: la detección se
tiene que mantener mientras se mueve.

**Si un color no se detecta** (la luz del lugar cambia el color que ve la
cámara): con el launch cerrado (la cámara atiende un solo cliente),

```bash
ros2 run caid_perception hsv_tuner --source http://lidiar-cam.local:81/stream
```

`1`/`2`/`3` elige el color, click sobre el cubo muestra su HSV, `s` guarda
`hsv_calib.yaml` para pegar en `caid_params.yaml` (`perception_node`, `hsv.*`).
Después `colcon build --packages-select caid_bringup`.

---

## 3. Calibración para la navegación

La navegación no usa los encoders: sabe cuánto avanzó por
**tiempo × velocidad**, corregido con la pared de enfrente cuando la ve (a menos
de 1,3 m). En un pasillo largo sin pared a la vista, si el robot anda a 0,85 de
lo pedido y la navegación cree que a 1,0, a las 4 celdas cuenta una de más y el
mapa queda corrido. En la simulación del 7 × 7, sin medir esto se pierde en el
primer pasillo; medido, no.

Lanzar **solo el agente** (la navegación manda `/cmd_vel` todo el tiempo y
pisaría los comandos de prueba; el panel de teleop también, cerrarlo):

```bash
ros2 launch caid_bringup caid.launch.xml camera:=false perception:=false navigation:=false manipulation:=false mission:=false
```

### 3.1 `odom.speed_scale` (la más importante)

Robot dentro del laberinto, centrado en un pasillo recto, mirando de frente una
pared a **más de 1 m** (el frontal lee más de 1,0):

```bash
ros2 topic echo --once /ultrasonic          # primer valor = d0
ros2 topic pub -r 20 -t 80 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
ros2 topic echo --once /ultrasonic          # primer valor = d1 (esperar a que frene)
```

80 mensajes a 20 Hz son 4 s, más 0,3 s hasta que el watchdog frena:
**`speed_scale = (d0 − d1) / (0.15 × 4.3)`**. Repetir 3 veces y promediar.

### 3.2 `maze.front_stop`

Robot **centrado** en una celda (medir con la cinta), mirando una pared:
`ros2 topic echo --once /ultrasonic`, el primer valor.

### 3.3 `maze.side_target`

Robot centrado entre dos paredes: el promedio de los dos laterales. (La
navegación lo reajusta sola, pero conviene arrancar cerca.)

### 3.4 Cargar los valores

En `caid2026-LIDiAR_ws/src/caid_bringup/config/caid_params.yaml`, sección
`navigation_node`:

```yaml
    maze:
      front_stop: 0.20      # 3.2
      side_target: 0.20     # 3.3
    odom:
      speed_scale: 1.0      # 3.1
```

```bash
cd ~/LIDiAR/caid2026-LIDiAR_ws && colcon build --packages-select caid_bringup
```

Anotar los valores medidos en el grupo: valen para este robot con esta batería.

---

## 4. Navegación autónoma sin cámara

**Dónde poner el robot:** afuera del laberinto, centrado frente a la entrada,
mirando hacia adentro, con su centro **30 cm antes** de la línea de la entrada
(el centro de una celda imaginaria de afuera). La navegación cuenta las celdas
desde ahí.

Terminal 1:

```bash
ros2 launch caid_bringup caid.launch.xml camera:=false perception:=false manipulation:=false mission:=false
```

En la terminal 1 tiene que aparecer `IMU listo: yaw ... = rumbo 0`. Si aparece
`Sin datos del IMU (/imu): giro por tiempo`, no llega el IMU: volver a la prueba 1.

Terminal 2, ver qué hace y por qué:

```bash
ros2 topic echo /navigation/status --field detail
```

Terminal 3, grabar (sirve para analizar después lo que pasó, celda por celda):

```bash
mkdir -p ~/pruebas && cd ~/pruebas
ros2 bag record -o explorar_$(date +%H%M) /ultrasonic /imu /cmd_vel /navigation/status /navigation/command /tf
```

Terminal 4, las órdenes. Robot quieto 2 s antes (el IMU reestima su sesgo):

```bash
# explorar
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 1, target_color: red, reset_map: true}"
# frenar (en cualquier momento)
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 0}"
# volver al inicio
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 3}"
```

Si algo se descontrola: `Ctrl+C` en la terminal 1. La ESP32 frena sola 0,3 s
después de dejar de recibir comandos.

**En este orden:**

1. **3 o 4 celdas** y frenar: ¿quedó centrado en el pasillo? ¿frenó en el
   centro de la celda?
2. **Un giro:** ¿giró 90° (no 80 ni 100)? ¿siguió derecho después?
3. **El laberinto entero:** sin cámara no hay cubo que buscar, así que recorre
   todo y termina en `EXPLORED_ALL`. Después, la orden de volver: tiene que
   llegar a la zona de inicio (`AT_START`).

Anotar lo que se ve a ojo ("en la tercera celda giró de más") junto con el
nombre de la grabación.

---

## 5. Navegación con flechas

Poner las flechas en los cruces, en la pared que el robot tiene enfrente al
llegar, apuntando al camino que tiene que tomar. La navegación sigue **solo las
flechas del color que busca** (`target_color` de la orden): para esta prueba,
flechas rojas y `target_color: red`; poner alguna de otro color para ver que la
ignore. Lanzar con cámara y percepción:

```bash
ros2 launch caid_bringup caid.launch.xml manipulation:=false mission:=false
```

Misma orden de explorar que en la prueba 4. En `/navigation/status`, cuando
decide por una flecha el detalle dice `flecha red`. Verificar que en cada cruce con flecha tome
ese camino, y que una flecha vista de reojo (de otro pasillo) no lo desvíe.

Grabar agregando `/perception/arrows` a la lista del `ros2 bag record`.

---

## 6. Misión completa

Cubos en sus plataformas de 10 cm, en callejones del laberinto; canastos en la
zona de inicio. Todo:

```bash
ros2 launch caid_bringup caid.launch.xml
```

Arrancar y frenar la misión:

```bash
ros2 topic pub --once /mission/start std_msgs/msg/Empty "{}"
ros2 topic pub --once /mission/stop std_msgs/msg/Empty "{}"
ros2 topic echo /mission/state
```

Probar primero con **un solo cubo**. Mirar por separado: que lo encuentre, que
se acerque a la distancia de agarre, que lo agarre, que vuelva y lo deje.

---

## 7. Mañana, con el router (red privada LIDIAR)

Mismo procedimiento con los datos del router: reflashear las dos placas
(`NOMBRE_RED` = LIDIAR, `IP_DE_LA_PC` = 192.168.1.10, la IP fija de la PC en
esa red) y conectar la PC al router por cable.

---

## 8. Si algo falla

| Síntoma | Causa probable | Qué hacer |
|---|---|---|
| La ESP32 no conecta a la red | 5 GHz o clave mal escrita | hotspot en 2,4 GHz; repetir el `sed` de 0.3 |
| Conecta pero no hay tópicos | IP del agente mal, aislamiento de clientes o `ROS_DOMAIN_ID` | `hostname -I` contra `grep AGENT_IP sdkconfig`; probar con hotspot; `export ROS_DOMAIN_ID=77` |
| `errno 98` al lanzar | quedó un agente viejo | cerrar la otra terminal o `docker ps` / `docker stop <id>` |
| Video que se corta | red cargada o mala señal | menos gente en la red; acercar el celular |
| `Sin datos del IMU (/imu)` | IMU desconectado o mal calibrado al prender | monitor de la ESP32; reiniciarla con el robot quieto |
| El yaw deriva con el robot quieto | se movió al prender (calibración mala) | reiniciar la ESP32 con el robot quieto en el piso |
| Cuenta una celda de más o de menos | `odom.speed_scale` o `maze.cell_length` | medirlos (3.1); centro a centro de dos pasillos con cinta |
| Ve paredes que no están, o al revés | un ultrasónico falla, o umbrales | `ros2 topic echo /ultrasonic` con el robot quieto en esa celda |
| Gira de más o de menos | inercia o signo del IMU | `turn.stop_lead` (más = frena antes), `turn.min_speed`; prueba de signo |
| Oscila de lado a lado | centrado muy fuerte | `centering.k_lateral` de 6 a 4 |
| Después de girar queda contra una pared | frenó pasado o corto del centro | medir `front_stop` (3.2) y `odom.stop_lead` |
| No detecta un color | luz distinta a la de la calibración | `hsv_tuner` (prueba 2) |

## 9. Probar en la PC sin el robot

El simulador usa la misma navegación y parámetros (pasillos de 60 cm):

```bash
ros2 launch caid_bringup sim_fisico.launch.xml
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand "{mode: 1, target_color: red, reset_map: true}"
```

En RViz la flecha roja es dónde está el robot simulado de verdad y el modelo
dónde cree la navegación que está: si se separan, se perdió.
