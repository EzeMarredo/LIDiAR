# esp32_main — Firmware del robot Armadillo (CAID 2026 · LIDiAR)

Firmware de la ESP32 principal del robot. Controla motores, encoders, ultrasónicos y el brazo 3 GDL + pinza, y se comunica con ROS 2 Jazzy mediante **micro-ROS** por WiFi (UDP).

La ESP32 no toma decisiones: ejecuta lo que le pide la PC, informa lo que mide y protege al robot (watchdog y freno por obstáculo). La lógica de alto nivel vive en el workspace de ROS 2.

---

## Novedades de esta versión

| Cambio | Detalle |
|---|---|
| **Control de movimiento en la ESP** | `motion.c` + tópicos nuevos `/motion/cmd` y `/motion/state` (los de antes no cambian). Rumbo, centrado, giros y freno con la pared corren a 100 Hz en la placa. Límites de micro-ROS en `app-colcon.meta` (6/5): recompilar la librería. Detalle en `README.md` |
| **Ultrasónicos: eco cruzado** | Filtro de saltos antes de la mediana: una lectura que salta recién vale si la siguiente la confirma (dos veces si coincide con lo que mide otro sensor) |
| **Ping sin bloquear** | Un intento de 100 ms por segundo; antes cortaba los datos ~0,45 s cada ~1,2 s con WiFi flojo |
| **`/wheel_ticks`** | Nuevo tópico con los pulsos **acumulados** de cada encoder. Lo usa `caid_navigation` para contar celdas y girar 90° |
| **Freno frontal a 5 cm** | `FRONT_STOP_CM` bajó de 15 a 5 cm. En pasillos de 32 cm, el robot tiene que llegar a ~7 cm de la pared para quedar en el centro de la celda |
| **WiFi sin ahorro de energía** | `esp_wifi_set_ps(WIFI_PS_NONE)`. Con el ahorro activado, los paquetes llegaban con 100–300 ms de retraso y el watchdog frenaba al robot sin motivo |
| **`RCCHECK` con motivo** | Si falla la creación de una entidad micro-ROS, el log muestra el error de rcl, no solo la línea |
| **Debug de motores** | `MOTOR_DEBUG` en `motor_driver.c` imprime duty y dirección de cada lado (apagado por defecto) |

---

## Estructura

```
esp32_main/
├── CMakeLists.txt
├── sdkconfig
├── components/
│   └── micro_ros_espidf_component/   # micro-ROS (colcon.meta modificado)
└── main/
    ├── CMakeLists.txt
    ├── main.c            # app_main + micro-ROS (nodo, tópicos, executor)
    ├── motor_driver.c    # PWM + DIR, cinemática diferencial (cmd_vel → duty)
    ├── encoder.c         # conteo de pulsos por ISR → RPM y pulsos acumulados
    ├── ultrasonic.c      # HC-SR04 en task propia, mediana de N muestras
    ├── safety.c          # watchdog de cmd_vel + freno por obstáculo frontal
    ├── arm.c             # servos del brazo con rampa, límites y estado
    └── include/
        ├── config.h      # pinout y parámetros (todo lo configurable está acá)
        ├── motor_driver.h
        ├── encoder.h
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
| `/wheel_rpm` | ESP32 → PC | `std_msgs/Float32MultiArray` | `[izquierda, derecha]` en RPM, sin signo, actualizado cada 1 s |
| `/wheel_ticks` | ESP32 → PC | `std_msgs/Int32MultiArray` | `[izquierda, derecha]` pulsos acumulados desde el arranque, sin signo (10 Hz) |
| `/imu` | ESP32 → PC | `sensor_msgs/Imu` | rumbo (yaw) en `orientation` (solo z, w), giro del robot sobre el piso en `angular_velocity.z`, aceleración (20 Hz). MPU6050 en SDA GPIO15, SCL GPIO0 |

- **Nodo:** `/esp32_main`
- **ROS_DOMAIN_ID:** `77`
- **QoS:** reliable (default de rclpy)

### Valores especiales en `/ultrasonic`
- `-1.0` → sensor sin respuesta (desconectado o falla)
- `3.0` → nada en rango (libre)

### `/wheel_ticks` vs `/wheel_rpm`
- `/wheel_rpm` se actualiza una vez por segundo: sirve para ver si las ruedas giran.
- `/wheel_ticks` cambia con cada pulso: es el que usa la navegación. Con 20 pulsos por vuelta y ruedas de ~65 mm, cada pulso son ~1 cm.
- Ninguno tiene signo (el encoder es de un solo canal). Navigation deduce el sentido del comando que mandó.

### Quién usa cada tópico en el workspace

| Tópico | Paquete |
|---|---|
| `/cmd_vel` | publica `caid_navigation` (**único publisher**) |
| `/ultrasonic`, `/imu` | escucha `caid_navigation` |
| `/arm/command`, `/arm/state` | `caid_manipulation` |

---

## Seguridad (safety.c)

Corre en su propia task (prioridad 10), independiente de micro-ROS, así que frena aunque se cuelgue la comunicación.

1. **Watchdog:** si no llega un `cmd_vel` en `CMD_TIMEOUT_MS` (300 ms), frena los motores.
   → `caid_navigation` publica `/cmd_vel` de forma continua a 20 Hz, incluso ceros para quedarse quieto.
2. **Obstáculo frontal:** si el ultrasónico frontal mide menos de `FRONT_STOP_CM` (**5 cm**), bloquea el avance (deja girar y retroceder). Navigation frena antes, a 7 cm; safety es la última barrera.
3. Si el sensor frontal no responde (`-1`), **no** frena, para que un cable flojo no deje al robot clavado. Lo avisa por log.

---

## Brazo (arm.c)

- 4 servos (base, hombro, codo, pinza) a 50 Hz por LEDC low-speed.
- Movimiento con **rampa** de 100°/s para evitar tirones y picos de corriente.
- **Límites mecánicos** como última barrera (hombro y codo: 15–165°). La calibración fina (offsets, poses, pinza) está en `caid_params.yaml` del workspace, no en el firmware.
- Pose de arranque (home): `[90, 150, 30, 90]`, igual a `poses.home` y `gripper.open_deg` del `manipulation_node`.

---

## Requisitos

- ESP-IDF **v5.5**
- `micro_ros_espidf_component` en `components/`
- PC con ROS 2 Jazzy y `micro_ros_agent`

### Límites de micro-ROS

El firmware usa **4 publishers y 2 suscripciones**. En `components/micro_ros_espidf_component/colcon.meta`:

```
-DRMW_UXRCE_MAX_PUBLISHERS=5
-DRMW_UXRCE_MAX_SUBSCRIPTIONS=4
```

Queda lugar para 1 publisher más. Si se agregan más, hay que subir el límite y **recompilar la librería** (ver abajo). Si no, aparece `Fallo ./main/main.c:<línea> (1)` al crear el publisher que no entra.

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

Si se modificó `colcon.meta`, recompilar micro-ROS primero (tarda varios minutos):

```bash
idf.py clean-microros
idf.py build flash monitor
```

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
ros2 topic list     # /cmd_vel /arm/command /arm/state /ultrasonic /wheel_rpm /wheel_ticks
```

> Recomendado: agregar `export ROS_DOMAIN_ID=77` al `~/.bashrc`.
> Cada vez que se reflashea la ESP32, reiniciar también el agente (si no, quedan nodos fantasma).

---

## Pruebas rápidas (solo con la ESP32)

| # | Prueba | Comando | Resultado esperado |
|---|---|---|---|
| 1 | Conexión | `ros2 topic list` | 6 tópicos |
| 2 | Brazo | `ros2 topic pub --once /arm/command std_msgs/msg/Float32MultiArray "{data: [45, 100, 60, 30]}"` | `/arm/state` llega a `[45, 100, 60, 30]` de a 2° |
| 3 | Límites | igual, con `[90, 5, 60, 90]` | El hombro queda en **15** |
| 4 | Watchdog | `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"` y cortar | En el monitor, un solo `Sin cmd_vel` al cortar |
| 5 | Encoders | `ros2 topic echo /wheel_ticks` y tocar GPIO 21 con un cable a GND | El valor de la derecha sube |
| 6 | Ultrasónicos | `ros2 topic echo /ultrasonic` con GPIO 34, 35 y 36 a GND | `[-1.0, -1.0, -1.0]` fijo |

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
| `Sin cmd_vel` salteado mientras se publica a 10 Hz | Señal WiFi débil | Acercar la ESP32 al router (RSSI mejor que −70 dBm) |
| `Obstaculo frontal: freno` sin sensor conectado | GPIO 34 al aire lee ruido | Conectar ECHO a GND o conectar el sensor |

---

## Pendientes

- [ ] Verificar **todos los pines** de `config.h` contra el esquemático (hoy solo los encoders son reales)
- [ ] Medir `WHEEL_BASE_M` y `MAX_WHEEL_SPEED_MS`
- [ ] Verificar el sentido de giro de los motores
- [ ] Medir los límites mecánicos reales del brazo
- [ ] Probar el freno con el ultrasónico frontal conectado
- [ ] Reconexión automática si se cae el agente
- [ ] Reemplazar `Float32MultiArray` del brazo por un msg de `caid_interfaces`
