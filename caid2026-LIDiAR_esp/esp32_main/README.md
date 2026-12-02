# esp32_main — Firmware del robot Armadillo (CAID 2026 · LIDiAR)

Firmware de la ESP32 principal del robot. Controla motores, encoders, ultrasónicos y el brazo 3 GDL + pinza, y se comunica con ROS 2 Jazzy mediante **micro-ROS** por WiFi (UDP).

La ESP32 no decide a dónde ir (eso lo hace la PC con el mapa y la cámara), pero **sí controla el movimiento**: con `/motion/cmd` la PC le pide "avanzá a v con este rumbo" o "girá hasta este rumbo" y la ESP cierra los lazos a 100 Hz con su giróscopo y sus ultrasónicos (`motion.c`), sin el retardo ni los huecos del WiFi. También protege al robot (watchdog y freno por obstáculo).

---

## Estructura

```
esp32_main/
├── CMakeLists.txt
├── sdkconfig
├── components/
│   └── micro_ros_espidf_component/   # micro-ROS (no está en git)
├── app-colcon.meta       # límites de micro-ROS de este firmware (6 publishers, 5 suscripciones)
└── main/
    ├── CMakeLists.txt
    ├── main.c            # app_main + micro-ROS (nodo, tópicos, executor)
    ├── motion.c          # control de movimiento a 100 Hz: única tarea que maneja los motores
    ├── motor_driver.c    # PWM + DIR, cinemática diferencial (velocidad de cada lado → duty)
    ├── encoder.c         # conteo de pulsos por ISR → RPM, pulsos con signo (sentido del motor)
    ├── odom.c            # odometría con encoders: ruedas sanas, avance, pose (va en /motion/state)
    ├── ultrasonic.c      # HC-SR04 en task propia: filtro de saltos (eco cruzado) + mediana
    ├── imu.c             # MPU6050: rumbo integrado, sesgo reestimado con el robot quieto
    ├── safety.c          # freno por obstáculo frontal + aviso de sensor desconectado
    ├── arm.c             # servos del brazo con rampa, límites y estado
    └── include/
        ├── config.h      # pinout y parámetros (todo lo configurable está acá)
        ├── motor_driver.h
        ├── encoder.h
        ├── odom.h
        ├── ultrasonic.h
        ├── safety.h
        └── arm.h
```

---

## Tópicos ROS 2

| Tópico | Dirección | Tipo | Contenido |
|---|---|---|---|
| `/cmd_vel` | PC → ESP32 | `geometry_msgs/Twist` | `linear.x` [m/s], `angular.z` [rad/s] |
| `/arm/command` | PC → ESP32 | `std_msgs/Float32MultiArray` | `[base, hombro, codo, pinza]` en grados de servo |
| `/arm/state` | ESP32 → PC | `std_msgs/Float32MultiArray` | `[base, hombro, codo, pinza]` posición actual en grados (10 Hz) |
| `/ultrasonic` | ESP32 → PC | `std_msgs/Float32MultiArray` | `[frontal, izquierdo, derecho]` en metros (10 Hz) |
| `/wheel_rpm` | ESP32 → PC | `std_msgs/Float32MultiArray` | `[FL, FR, RL, RR]` en RPM (5 Hz) |
| `/wheel_ticks` | ESP32 → PC | `std_msgs/Int32MultiArray` | `[FL, FR, RL, RR]` pulsos acumulados (10 Hz) |
| `/imu` | ESP32 → PC | `sensor_msgs/Imu` | rumbo (z, w), giro del robot en `angular_velocity.z` (20 Hz) |
| `/motion/cmd` | PC → ESP32 | `std_msgs/Float32MultiArray` | orden de movimiento (ver abajo) |
| `/motion/state` | ESP32 → PC | `std_msgs/Float32MultiArray` | estado del control de movimiento (20 Hz) |

- **Nodo:** `/esp32_main`
- **ROS_DOMAIN_ID:** `77`
- **QoS:** best effort (en la PC, suscribirse con `qos_profile_sensor_data`)

### `/motion/cmd` y `/motion/state` (motion.c, motion.h)

`[seq, modo, ...]`; `seq` cambia con cada orden nueva (la misma orden se reenvía a 20 Hz y sirve de watchdog).

| Modo | Datos | Qué hace la ESP |
|---|---|---|
| 0 STOP | — | frena |
| 1 VEL | `v, w` | lazo abierto, como `/cmd_vel` |
| 2 FWD | `v, rumbo, front_stop, flags` | avanza con el rumbo fijo (lazo de rumbo + lazo de giro con el giróscopo); flags 1 = centrarse entre las paredes, 2 = corregir la deriva del giróscopo con las paredes; frena sola con la pared de adelante a `front_stop` m |
| 3 TURN | `—, rumbo, sentido` | gira en el lugar hasta el rumbo (+1 izquierda, −1 derecha) y avisa con estado DONE |
| 9 PARAMS | ganancias | las manda `navigation_node` (sección `esp` de `caid_params.yaml`) con el robot quieto |

`/motion/state` = `[seq, modo, estado, error de rumbo, desvío lateral, giro medido, giro mandado, paquetes de parámetros, avance m, velocidad m/s, x, y, ruedas en uso]`; estados: 0 quieto, 1 en curso, 2 giro terminado, 3 trabado (pide girar y no gira), 4 frenado por la pared, 5 sin órdenes, 6 sin IMU. Los últimos 5 son la odometría con encoders (ver abajo); un nodo que lee solo los primeros 8 sigue andando igual.

### Odometría con encoders (odom.c)

Los 4 encoders son de ranura (20 por vuelta, rueda de 65 mm → ~1 cm por pulso). El encoder no sabe para qué lado gira la rueda: el signo lo pone el sentido del último comando de ese motor (`motor_driver.c` llama a `encoder_set_sign`; al frenar se conserva el último sentido, lo que rueda por inercia también cuenta).

A 100 Hz, dentro de la tarea de `motion.c`:

- **Ruedas sanas:** cada ~30 pulsos se compara cada rueda con la mediana de las demás; una que cuenta menos de la mitad o más del doble queda afuera hasta que vuelva a contar bien. Además `ENC_USE_MASK` (config.h) saca ruedas a mano: hoy `0x0E`, sin el **delantero izquierdo** que anda mal. Arreglado, poner `0x0F`.
- **Avance:** promedio del lado izquierdo y el derecho (cada uno con sus ruedas sanas). Con un solo lado sano, el avance cuenta solo si el robot casi no gira.
- **Rumbo:** el del giróscopo (en skid-steer las ruedas patinan al girar: los encoders no sirven para el rumbo). Con avance y rumbo se integra la pose `x, y`.
- `ruedas en uso` (`/motion/state[12]`): bits FL=1, FR=2, RL=4, RR=8; 0 = sin odometría. `nav_monitor` lo muestra abajo ("encoders 0.23 m/s (FR RL RR)").

`/wheel_ticks` y `/wheel_rpm` siguen igual (pulsos sin signo, para el panel de teleop).

El lazo de giro (PI sobre el giróscopo) es lo que más cambia el comportamiento: mide cuánto gira el robot de verdad y corrige lo que los motores no hacen. En la grabación del 30/11 el robot pedía girar a la derecha al máximo y seguía contra la pared izquierda.

### Valores especiales en `/ultrasonic`
- `-1.0` → sensor sin respuesta (desconectado o falla)
- `3.0` → nada en rango (libre)

### Quién usa cada tópico en el workspace

| Tópico | Paquete |
|---|---|
| `/cmd_vel` | publica `caid_teleop` (teleop_gui) y `caid_navigation` con el firmware viejo |
| `/motion/cmd`, `/motion/state` | `caid_navigation` (`control.on_esp`), `nav_monitor` (solo mira) |
| `/ultrasonic`, `/imu`, `/wheel_ticks` | escucha `caid_navigation` |
| `/arm/command`, `/arm/state` | `caid_manipulation` |

---

## Seguridad (motion.c + safety.c)

`motion.c` corre en su propia task (prioridad 10, núcleo 1), independiente de micro-ROS, así que frena aunque se cuelgue la comunicación. Es la **única** que maneja los motores.

1. **Watchdog:** si no llega una orden en `CMD_TIMEOUT_MS` (300 ms, `/cmd_vel`) o `MOTION_CMD_TIMEOUT_MS` (700 ms, `/motion/cmd`: la ESP frena sola con la pared, un hueco corto del WiFi no tiene por qué parar el robot), frena los motores.
   → Hay que publicar **de forma continua** (10–20 Hz), incluso STOP / ceros para quedarse quieto.
2. **Obstáculo frontal:** si el ultrasónico frontal mide menos de `FRONT_STOP_CM` (5 cm), bloquea el avance (deja girar y retroceder).
3. Si el sensor frontal no responde (`-1`), **no** frena, para que un cable flojo no deje al robot clavado. Lo avisa por log (`safety.c`).

El ping al agente micro-ROS es de un intento corto (100 ms) por segundo y se da el enlace por caído recién tras 4 fallos seguidos. Antes (200 ms × 3 intentos) bloqueaba el executor ~0,45 s cada vez que se perdía una respuesta: en la grabación del 30/11 los datos se cortaban así cada ~1,2 s.

---

## Cambio de frecuencia del PWM (500 Hz → 10 kHz)

`MOTOR_PWM_FREQ_HZ` en `config.h`. El código no necesita otro cambio (10 bits de
resolución alcanzan hasta ~78 kHz). La velocidad **máxima** no cambia (al 100 % el
motor recibe tensión continua a cualquier frecuencia); lo que cambia es cómo
responde con potencias intermedias. Después de flashear, volver a medir con el
panel de teleop (`MOTOR_DEBUG 1` en `motor_driver.c` imprime la potencia):

1. `MOTOR_MIN_DUTY`: la potencia mínima con la que el robot **arranca a avanzar**
   desde quieto en el piso de la pista (subir de a 25 hasta que se mueva; poner un poco más).
2. `MOTOR_MIN_DUTY_TURN`: lo mismo girando en el lugar.
3. `MAX_WHEEL_SPEED_MS`: velocidad real al 100 % (no debería cambiar).
4. En `caid_params.yaml`: `odom.motor_min_frac = MOTOR_MIN_DUTY / 1023` y medir de
   nuevo `odom.speed_scale` (README_navegacion_imu.md). El lazo de giro de la ESP y el
   acercamiento a pulsos se ajustan solos.

Si los ultrasónicos empiezan a leer peor con los motores andando (ruido eléctrico del
PWM), separar los cables de los motores de los de los sensores.

## Brazo (arm.c)

- 4 servos (base, hombro, codo, pinza) a 50 Hz por LEDC low-speed.
- Movimiento con **rampa** de 100°/s para evitar tirones y picos de corriente.
- **Límites mecánicos** como última barrera: base 0–170° (0 = derecha; entre 65 y 120 solo 90, para no tapar la ESP32-CAM), hombro 70–160° (70 arriba), codo 30–70° (30 arriba), pinza 85–150° (85 cerrada). La calibración fina (offsets, poses, pinza) está en `caid_params.yaml` del workspace, no en el firmware.
- Pose de arranque (home): `[90, 70, 70, 150]`, igual a `poses.home` y `gripper.open_deg` del `manipulation_node`.

---

## Requisitos

- ESP-IDF **v5.5**
- `micro_ros_espidf_component` en `components/`
- PC con ROS 2 Jazzy y `micro_ros_agent`

### Límites de micro-ROS

El firmware usa 6 publishers y 4 suscripciones. Los límites están en **`app-colcon.meta`** (en esta carpeta, versionado; el componente lo toma solo):

```
-DRMW_UXRCE_MAX_PUBLISHERS=6
-DRMW_UXRCE_MAX_SUBSCRIPTIONS=5
```

Si se cambian estos valores hay que **recompilar la librería** (ver abajo). Si no, aparece `Fallo ./main/main.c:<línea> (1)` al crear el sexto publisher.

---

## Compilar y flashear

### 1. Configurar

Red WiFi y agente micro-ROS (desde la raíz del repo; pide la clave sin mostrarla):

```bash
./red/configurar_placas.sh          # red privada LIDIAR, agente en 192.168.1.10
./red/configurar_placas.sh otra     # otra red: pide nombre, clave e IP de la PC
```

Escribe la clave solo en `sdkconfig`, `sdkconfig.defaults.local` y
`esp32_cam/main/wifi_secrets.h`, los tres en `.gitignore`. En `sdkconfig.defaults`
(versionado) está la red LIDIAR **sin clave**. Paso a paso completo, con el router y
la PC: [`red/README_red.md`](../../red/README_red.md). El tamaño de flash (4 MB) ya
viene en `sdkconfig.defaults`.

> ⚠️ No usar `idf.py menuconfig` para la red: la clave queda en `sdkconfig` igual,
> pero es fácil terminar copiándola a `sdkconfig.defaults` y subiéndola a git.

### 2. Compilar

```bash
idf.py build flash monitor
```

Si se modificó `app-colcon.meta` (o es la primera vez con esta versión, que sube los límites a 6/5), recompilar micro-ROS primero (tarda varios minutos). Sin internet, reusando las fuentes que ya están bajadas:

```bash
cd components/micro_ros_espidf_component
rm -rf libmicroros.a include micro_ros_src/install micro_ros_src/build micro_ros_src/log
cd ../..
idf.py build flash monitor
```

(`idf.py clean-microros` también sirve, pero borra las fuentes y las vuelve a bajar de GitHub.)

Para verificar que tomó los límites:

```bash
grep -rn "define RMW_UXRCE_MAX_PUBLISHERS" components/ --include=config.h
```

---

## Ejecutar

### Terminal 1 — monitor de la ESP32
```bash
idf.py monitor
```

### Terminal 2 — agente micro-ROS
```bash
export ROS_DOMAIN_ID=77
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

En el monitor tiene que aparecer:
```
I MAIN: micro-ROS listo (domain 77)
```

### Terminal 3 — verificar
```bash
export ROS_DOMAIN_ID=77
ros2 daemon stop
ros2 node list      # /esp32_main
ros2 topic list     # /cmd_vel /arm/command /arm/state /ultrasonic /wheel_rpm
```

> Recomendado: agregar `export ROS_DOMAIN_ID=77` al `~/.bashrc`.

---

## Pruebas rápidas

```bash
# Brazo: /arm/state tiene que avanzar de a 2° hasta el objetivo
ros2 topic echo /arm/state
ros2 topic pub --once /arm/command std_msgs/msg/Float32MultiArray "{data: [45, 100, 60, 30]}"

# Límites: el hombro tiene que quedar en 15, no en 5
ros2 topic pub --once /arm/command std_msgs/msg/Float32MultiArray "{data: [90, 5, 60, 90]}"

# Motores + watchdog: sin avisos mientras publica; un solo "Sin cmd_vel" al cortar
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"

# Sensores
ros2 topic echo /ultrasonic
ros2 topic echo /wheel_rpm
```

### Debug de motores sin hardware

En `motor_driver.c`, `#define MOTOR_DEBUG 1` imprime el duty y la dirección de cada lado en cada `cmd_vel`. Ponerlo en `0` con los motores conectados.

---

## Problemas comunes

| Síntoma | Causa | Solución |
|---|---|---|
| `Fallo ./main/main.c:<línea> (1)` al crear un publisher | Límite de micro-ROS | Subir límites en `colcon.meta` + `idf.py clean-microros` |
| `ros2 node list` vacío | `ROS_DOMAIN_ID` distinto de 77 en la terminal | `export ROS_DOMAIN_ID=77` + `ros2 daemon stop` |
| `Waiting for at least 1 matching subscription` | Igual que el anterior, o la ESP32 se desconectó | Revisar domain ID y el monitor |
| Varios `/esp32_main` | Nodos fantasma de reinicios anteriores | Reiniciar el agente y apretar EN/RST en la ESP32 |
| `Sin cmd_vel` salteado mientras se publica | Señal WiFi débil | Acercar la ESP32 al router (RSSI mejor que −70 dBm) |
| `Obstaculo frontal: freno` sin sensor conectado | GPIO 34 al aire lee ruido | Conectar ECHO a GND o conectar el sensor |

---

## Pendientes

- [ ] Verificar **todos los pines** de `config.h` contra el esquemático (hoy solo los encoders son reales)
- [ ] Medir `WHEEL_BASE_M` y `MAX_WHEEL_SPEED_MS`
- [ ] Verificar el sentido de giro de los motores
- [ ] Medir los límites mecánicos reales del brazo
- [ ] Probar el freno con el ultrasónico frontal conectado
- [ ] Arreglar el encoder delantero izquierdo y poner `ENC_USE_MASK 0x0F`
- [ ] Reconexión automática si se cae el agente
- [ ] Reemplazar `Float32MultiArray` del brazo por un msg de `caid_interfaces`
- [ ] Consultar con la organización la arquitectura de red (Art. 8–10 del reglamento) y si los encoders están permitidos
