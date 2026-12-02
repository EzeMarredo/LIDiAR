# caid_camera

Convierte el stream MJPEG de la ESP32-CAM en topics de imagen de ROS 2 con la menor latencia posible.

## Firmware (`caid2026-LIDiAR_esp/esp32_cam`)

| URL | Qué es |
|---|---|
| `http://<IP>:81/stream` | Stream MJPEG (lo consume `camera_node`) |
| `http://<IP>/capture` | Un JPEG, para mirar en el navegador |
| `http://<IP>/status` | Ajustes actuales del sensor (JSON) |
| `http://<IP>/control?var=<nombre>&val=<entero>` | Cambia un ajuste en vivo |

El stream tiene su propio servidor (puerto 81): su handler es un bucle infinito y, si compartiera servidor con `/control`, no se podría ajustar la cámara mientras alguien mira el video.

Ajustes útiles de `/control`: `awb`, `awb_gain`, `wb_mode` (balance de blancos), `aec`, `aec_value` (exposición), `agc`, `agc_gain` (ganancia), `vflip`, `hmirror` (orientación), `quality`.

## Nodo

| Topic | Tipo |
|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` (bgr8), QoS sensor data |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` (el JPEG original) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` |

- `header.frame_id = camera_optical_frame`.
- `header.stamp` = instante de llegada − `latency_s`.
- Al arrancar manda a la cámara los ajustes de `sensor.names` / `sensor.values`.
- Se reconecta solo si la cámara se reinicia o se corta el WiFi (timeout de 3 s).

**Por qué un lector propio y no `cv2.VideoCapture`:** FFmpeg acumula cuadros en un buffer. Si la PC procesa más lento de lo que llega el video, la imagen procesada queda cada vez más vieja. Acá un hilo lee sin parar y se guarda solo el último JPEG completo.

## Probar sin la placa

```bash
ros2 run caid_camera fake_esp32cam --images fotos/
ros2 run caid_camera camera_node --ros-args \
  -p url:=http://127.0.0.1:8081/stream -p control_url:=http://127.0.0.1:8080
```

## Servo de la cámara (gira izquierda-derecha)

Firmware (`esp32_cam`): `/control?var=servo&val=<0..180>`, GPIO13 directo a la señal
del servo (está debajo de la cámara: no se cruza en la imagen). Gira
con una rampa de `SERVO_SPEED_DPS` (180 °/s) y `/status` informa `servo` y `servo_target`.

`camera_node`:

| Tópico | Tipo | |
|---|---|---|
| `/camera/pan/command` | `std_msgs/Float32` | ángulo pedido en grados, + = izquierda, 0 = adelante |
| `/camera/pan/state` | `std_msgs/Float32` | ángulo estimado ahora (misma rampa que el firmware), 20 Hz |
| `/camera/joint_states` | `sensor_msgs/JointState` | `camera_pan_joint` del URDF: la TF de la cámara gira con el servo |

Así las posiciones de cubos y flechas (percepción, en `base_link`) siguen valiendo con
la cámara girada. La navegación (strategy `vision`) gira la cámara para mirar los
pasillos laterales de cada cruce en vez de girar el robot. A mano: slider CÁMARA en
`nav_monitor` o SERVO CÁMARA en `teleop_gui`.

**Calibrar** (`caid_params.yaml`, `camera_node`): `pan.center_deg` = valor del servo
con la cámara mirando derecho al frente; `pan.sign: -1.0` si al pedir +30 la cámara
gira a la derecha. En el URDF `cam_pan_r` (lente adelante del eje del servo) queda en
0: el servo está justo debajo de la cámara.
