# Navegación con IMU (MPU6050) y encoders

## Qué cambió

| Antes | Ahora | Por qué |
|---|---|---|
| Giro de 90° contando pulsos de rueda (`turn.ticks_90`) | Giro hasta que el **yaw del IMU** cambia 90° | En un skid-steer las ruedas patinan de costado al girar: los pulsos no dicen cuánto giró el robot |
| Centrado PD con los ultrasónicos (derivaba la señal para estimar el rumbo) | **Rumbo medido** por el IMU + desvío lateral de los ultrasónicos | El rumbo medido amortigua sin derivar una señal ruidosa de 10 Hz |
| Distancia por tiempo × velocidad | **Encoders** (la ESP mide el avance, `odom.c`), corregidos con la **pared de enfrente** y con los **bordes de las aberturas laterales** | La velocidad real cambia con la batería, el piso y el PWM; sin encoders que midan se vuelve a tiempo × velocidad |
| Frena en cada celda | **Pasa de largo** por pasillos rectos; frena solo donde hay algo que decidir | Más rápido y sin perder bifurcaciones |

Tópico del firmware: **`/imu`** (`sensor_msgs/Imu`, 20 Hz): rumbo en
`orientation` (solo z y w, envuelto en ±180°; la navegación lo desenvuelve) y
giro del robot sobre el piso en `angular_velocity.z` (+ = izquierda). Si no
llega, la navegación gira por tiempo (`turn.time_90`) y avisa.

## Avance medido con los encoders

La ESP integra el avance con las ruedas que cuentan bien (hoy FR, RL y RR: el
delantero izquierdo queda afuera, ver `esp32_main/README.md`) y lo manda en
`/motion/state[8..12]`. La navegación lo usa para:

- contar las celdas (el avance ya no es velocidad pedida × tiempo);
- lo que el robot rueda por inercia al frenar en una celda (se sigue sumando quieto);
- detectar que está trabado sin pared adelante;
- la pose en el acercamiento de costado al cubo (avance + giróscopo de la ESP, a 100 Hz), y
  dónde quedó al terminar: si el acercamiento lo llevó a otra celda, el mapa lo sabe y la
  vuelta al inicio con el cubo sale de la celda correcta.

Si los encoders no miden (el frontal se acerca 20 cm a una pared y el avance medido no
cambia), los deja de usar y vuelve a tiempo × velocidad (lo dice en el log). Parámetros:
`odom.encoders`, `odom.encoder_scale` (avance real / medido: si en 3 m el robot cree que
anduvo 2.9, poner 1.03), `odom.front_gain_encoders`.

## Flechas: a qué cruce corresponde cada una

Cada flecha se guarda con su **posición en el mapa** (dónde estaba el robot + lo que
mide la cámara). En cada cruce:

- a más de media celda + `arrows.here_margin` adelante: es de una pared más adelante,
  sigue derecho aunque se abra un costado ("sigo hasta la flecha roja, 1.2 m adelante");
- más cerca: es de este cruce, dobla hacia donde apunta;
- ya quedó atrás: se descarta.

Antes se decidía solo por cuán al costado estaba la flecha: una flecha vista de lejos
se aplicaba en el primer cruce, o se pasaba de largo el cruce de la flecha.
Sin flechas del color buscado, sigue la flecha de otro color que falte entregar
(`arrows.follow_other`, colores en `/mission/pending`): lleva a ese cubo, que la misión
agarra al verlo. Antes ahí decidía la regla de la mano.

## Control de movimiento en la ESP (firmware con `motion.c`)

Con `control.on_esp: true` (por defecto en `caid_params.yaml`) y el firmware nuevo,
los lazos rápidos corren en la ESP32 a 100 Hz con sus propios sensores:

| Qué | Dónde estaba | Dónde está | Por qué |
|---|---|---|---|
| Rumbo + centrado entre paredes | PC, 20 Hz, datos por WiFi | ESP, 100 Hz | sin el retardo ni los huecos del WiFi (en la pista: cortes de 0,45 s cada 1,2 s) |
| Velocidad de giro real | no se medía (lazo abierto) | PI sobre el giróscopo | en la pista el robot pedía girar al máximo y no giraba: el integrador sube hasta que gira |
| Giro de 90°/180° | PC, frena por predicción con datos viejos | ESP, frena con el giro medido en el momento | más preciso, no se queda trabado por falta de potencia |
| Deriva del giróscopo con las paredes | PC (corría el rumbo objetivo) | ESP (corrige el rumbo del IMU) | el `/imu` que ve la PC ya viene corregido |
| Freno con la pared de adelante | PC | ESP (y la PC igual decide la celda) | frena con la lectura fresca |
| Celdas, mapa, decisiones, flechas, cubos | PC | PC | necesitan la cámara y el mapa |

La navegación manda por `/motion/cmd` "avanzá a v con este rumbo" o "girá hasta
este rumbo" y lee `/motion/state` (cuándo terminó el giro). Si la ESP no publica
`/motion/state` (firmware viejo) o no hay IMU, sigue como antes por `/cmd_vel`
(lo avisa en el log). Las ganancias se ajustan en `caid_params.yaml` (secciones
`centering`, `turn` y `esp`) **sin reflashear**: la navegación se las manda a la
ESP cada vez que el robot está quieto.

Ajuste en la pista (con `monitor:=true` se ve el giro que manda la ESP):

| Síntoma | Mirar |
|---|---|
| Avanzando oscila de lado a lado | bajar `esp.rate_kp` / `esp.rate_ki`, o `centering.k_lateral` |
| Tarda en corregir cuando se tuerce | subir `esp.rate_ki` (3 → 5) |
| Giros en el lugar lentos | subir `esp.turn_w_max` (si el robot no llega, el integrador ya manda el 100 %) |
| Se pasa en los giros | subir `turn.stop_lead`; bajar `esp.turn_w_max` |
| Frena corto en los giros | bajar `turn.stop_lead` |

Simulación: `sim_robot` corre la misma lógica (`caid_navigation/esp_motion.py`,
copia de `motion.c`) y `test_closed_loop.py` prueba los dos modos.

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
