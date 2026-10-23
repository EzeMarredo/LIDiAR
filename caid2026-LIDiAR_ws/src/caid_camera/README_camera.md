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
