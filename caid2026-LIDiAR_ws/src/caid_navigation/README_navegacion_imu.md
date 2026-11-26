# Navegación con IMU (MPU6050) y sin encoders

## Qué cambió

| Antes | Ahora | Por qué |
|---|---|---|
| Giro de 90° contando pulsos de rueda (`turn.ticks_90`) | Giro hasta que el **yaw del IMU** cambia 90° | En un skid-steer las ruedas patinan de costado al girar: los pulsos no dicen cuánto giró el robot |
| Centrado PD con los ultrasónicos (derivaba la señal para estimar el rumbo) | **Rumbo medido** por el IMU + desvío lateral de los ultrasónicos | El rumbo medido amortigua sin derivar una señal ruidosa de 10 Hz |
| Distancia por encoders | **Tiempo × velocidad**, corregido con la **pared de enfrente** y con los **bordes de las aberturas laterales** | Sin encoders; una pared a menos de 70 cm adelante, o una pared lateral que se termina, dan la posición absoluta |
| Frena en cada celda | **Pasa de largo** por pasillos rectos; frena solo donde hay algo que decidir | Más rápido y sin perder bifurcaciones |

Tópico del firmware: **`/imu`** (`sensor_msgs/Imu`, 20 Hz): rumbo en
`orientation` (solo z y w, envuelto en ±180°; la navegación lo desenvuelve) y
giro del robot sobre el piso en `angular_velocity.z` (+ = izquierda). Si no
llega, la navegación gira por tiempo (`turn.time_90`) y avisa.

## 1. Cableado del MPU6050 (GY-521)

| GY-521 | ESP32 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO15 |
| SCL | GPIO0 |
| AD0, INT, XDA, XCL | sin conectar |

GPIO15 y GPIO0 son pines de arranque que tienen que estar en alto al prender:
los pull-ups del GY-521 los dejan así. Los encoders siguen en 5, 2, 13 y 14
(`/wheel_ticks`). El firmware calcula la vertical con el acelerómetro al
arrancar, así que el módulo puede ir en cualquier orientación, pero **fijo**
(cinta doble faz de espuma: amortigua la vibración de los motores).

## 2. Flashear y verificar

```bash
get_idf
cd ~/LIDiAR/caid2026-LIDiAR_esp/esp32_main
idf.py build && idf.py -p /dev/ttyUSB0 flash monitor
```

Con el robot **quieto** al prender, en el monitor:

```
I (...) imu: bias giroscopo [deg/s]: x=... y=... z=...
I (...) imu: vertical en ejes del chip: (...) -> eje vertical +Z (|g| = 9.8 m/s2)
I (...) imu: IMU lista
```

Si dice "gravedad medida ... ¿se movió el robot?", se movió durante la
calibración: dejarlo quieto (reintenta solo).

**Sesgo con el robot quieto:** el sesgo del giróscopo cambia con la temperatura
(el chip se calienta los primeros minutos). El firmware lo reestima cada vez que
el robot está quieto, es decir sin comandos de movimiento hace 0,3 s y girando
menos de 2 °/s. En la simulación, sin esto el rumbo deriva ~15° por minuto.

Prueba de signo: girar el robot **a mano 90° a la izquierda** (antihorario visto
desde arriba). En el panel de teleop (IMU), el yaw tiene que subir a ~+90. Si
baja: `IMU_YAW_SIGN -1.0f` en `config.h`. El botón YAW = 0 sirve para medir giros.

## 3. Calibraciones en la pista (en este orden)

1. **`maze.cell_length`**: centro a centro de dos pasillos, con cinta métrica.
2. **`odom.speed_scale`** (velocidad real / pedida). Sin encoders es lo que más
   importa en pasillos largos sin pared adelante. En un lugar abierto, robot a
   ~1,2 m de una pared, mirándola de frente:
   ```bash
   ros2 topic echo --once /ultrasonic          # anotar el primer valor (frente): d0
   ros2 topic pub -r 20 -t 80 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
   ros2 topic echo --once /ultrasonic          # d1
   ```
   80 mensajes a 20 Hz son 4 s de comando, más 0,3 s hasta que el watchdog de la
   ESP32 frena: `speed_scale = (d0 − d1) / (0.15 × 4.3)`. Repetir 3 veces y
   promediar. Después la navegación la sigue ajustando sola cada vez que se
   acerca a una pared.
3. **`turn.min_speed`**: en el panel de teleop, bajar GIRO hasta el mínimo con el
   que el robot todavía gira en el lugar; poner un poco más.
4. **`maze.front_stop`**: con el robot centrado en una celda frente a una pared,
   la lectura del frontal. Es la referencia de todas las correcciones con la pared
   de enfrente: 2 cm mal acá son 2 cm de error en cada parada.
5. **`odom.stop_lead`** (cuánto sigue por inercia al frenar, en segundos): con el
   frontal mirando una pared a ~1 m, mandar avance y cortar, mirando el frontal:
   ```bash
   ros2 topic pub -r 20 -t 30 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
   ros2 topic echo /ultrasonic --field data     # en otra terminal, antes de lo anterior
   ```
   El frontal baja ~1,3 cm por lectura (10 Hz) mientras anda. Cuando la ESP32
   corta los motores (0,3 s después del último mensaje, por el watchdog) las
   lecturas empiezan a bajar menos hasta quedar fijas: lo que baja desde la
   primera lectura "más corta" hasta que se queda quieto es d.
   `stop_lead = d / (0.15 × speed_scale)`.
   Si en las celdas sin pared adelante el robot frena sistemáticamente pasado del
   centro, subirlo; si frena corto, bajarlo.

Todo en `caid_bringup/config/caid_params.yaml`, sección `navigation_node`, y
`colcon build --packages-select caid_bringup`.

## 4. Probar sin el robot

```bash
ros2 launch caid_bringup sim_fisico.launch.xml
ros2 topic pub --once /navigation/command caid_interfaces/msg/NavCommand \
  "{mode: 1, target_color: red, reset_map: true}"
```

Con `maze:=8x8` el simulador usa el laberinto de 3,2 × 3,2 m de
`docs/laberinto_8x8.pdf` (el que se arma para probar el robot real), así se puede
comparar celda por celda lo que hace el robot simulado y el real:

```bash
ros2 launch caid_bringup sim_fisico.launch.xml maze:=8x8
```

El robot simulado (`sim_robot`) tiene los defectos del real: velocidad distinta
de la pedida, giro que patina, un lado que empuja más, IMU con sesgo y
ultrasónicos con cono, ruido y retardo. En RViz, la flecha roja es dónde está de
verdad y el modelo dónde cree `navigation_node` que está.

Tests en lazo cerrado (exploran todo el laberinto, verifican el mapa y la vuelta):

```bash
cd ~/LIDiAR/caid2026-LIDiAR_ws/src/caid_navigation
python3 -m pytest test/test_closed_loop.py -v
python3 test/test_closed_loop.py      # tabla con IMU / sin IMU
```

## 5. Si algo falla en la pista

| Síntoma | Mirar |
|---|---|
| Gira de más o de menos | `turn.stop_lead` (más = frena antes), `turn.min_speed`; signo del IMU |
| Oscila en el pasillo | bajar `centering.k_lateral` (6 → 4) |
| Se va contra una pared de a poco | yaw con deriva: dejar el robot quieto 2 s al prender; ver el sesgo en el monitor |
| Cuenta una celda de más/menos en pasillos largos | `odom.speed_scale` y `maze.cell_length` |
| Se frena en cada celda | lecturas laterales cerca de `side_wall_max` (el pasar de largo exige < 80 % del umbral) |
| Después de girar queda corrido hacia una pared, en celdas abiertas a los costados | llegó a la celda pasado o corto. El frontal solo corrige el avance si el robot mira derecho (`odom.front_max_yaw_deg`, 4°): inclinado, el cono ve paredes de la columna de al lado. Si pasa igual: medir de nuevo `odom.speed_scale` |
| Roza las paredes al girar en el lugar | el robot gira sobre su centro: necesita la mitad de su diagonal libre a cada lado. Medir la diagonal del chasis; con 20 × 20 cm en un pasillo de 38 cm el margen es ~5 cm |
