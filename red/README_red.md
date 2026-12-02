# Red privada del robot (LIDIAR)

Cómo armar y usar la red del robot desde **cualquier compu del equipo**. El
robot habla con la PC por WiFi: la ESP32 principal con el agente micro-ROS y la
ESP32-CAM con el video. Todo pasa por un router propio, sin Internet y sin otros
dispositivos, para que nada compita con el robot por la red.

| Parte | Qué | Quién y cuándo |
|---|---|---|
| A | Configurar el router | uno, una sola vez |
| B | Preparar tu PC | cada uno, una vez por PC |
| C | Configurar y flashear las placas | cuando cambia la red o el firmware |
| D | Usar el robot | cada vez |
| E | Mirar desde otra PC | opcional |
| F | Usar otra red (hotspot) | si no está el router |

> **Las claves no van a git.** La clave de la red solo se escribe en
> `sdkconfig`, `sdkconfig.defaults.local` y `wifi_secrets.h`, que están en
> `.gitignore`, y la escribe el script `red/configurar_placas.sh`. Antes de cada
> commit, mirar `git status`. El monitor serie de la ESP32 imprime la clave al
> conectarse (`connected to ap SSID:... password:...`): no compartir esa línea.

---

## Cómo es la red

```
                        Router LIDIAR  192.168.1.1
                        WiFi 2,4 GHz, canal fijo, sin Internet
                 ┌──────────────┼──────────────────┐
            cable│          WiFi│              WiFi│
   PC del robot  │     ESP32 principal        ESP32-CAM
   192.168.1.10  │     IP por DHCP            IP por DHCP
   (IP fija)     │     manda todo a           se llama
   agente        │     192.168.1.10:8888      lidiar-cam.local
   micro-ROS,    │     (UDP, micro-ROS)       (video :81, control :80)
   cámara, YOLO, │
   navegación    │     Otras PCs (opcional): WiFi LIDIAR por DHCP, solo miran
```

Tres decisiones y el porqué de cada una:

1. **La PC del robot tiene IP fija, 192.168.1.10.** La ESP32 principal no
   busca al agente: tiene su IP compilada en el firmware. Si la PC cambiara de
   IP, habría que reflashear. Con la IP fija, **cualquier** PC del equipo puede
   ser la PC del robot sin tocar el firmware. Una sola a la vez: dos PCs con la
   misma IP se pisan.
2. **La PC va por cable al router.** El video de la cámara viaja por el aire
   de la cámara al router. Si la PC también estuviera por WiFi, cada imagen
   cruzaría el aire **dos veces** (cámara → router → PC), y en WiFi todos los
   equipos del canal se turnan para transmitir: el doble de tiempo de aire para
   lo mismo, más colisiones y más cortes. Por cable, el aire solo lleva el
   tramo de las placas.
3. **La cámara se encuentra por nombre (`lidiar-cam.local`, mDNS),** así su IP
   puede cambiar sin que importe. La ESP32 principal no necesita nombre: es ella
   la que le habla a la PC.

---

## Parte A: el router (una sola vez)

Se entra desde una PC conectada al router (por cable o por WiFi) en
**http://192.168.1.1**. Los menús cambian según la marca; los nombres de abajo
son los habituales.

| Opción | Valor | Por qué |
|---|---|---|
| Usuario y clave de administración | cambiar las de fábrica (`admin`/`admin`) | cualquiera conectado podría cambiar la red |
| Nombre de la red (SSID) | `LIDIAR` | es el que trae el firmware |
| Seguridad | WPA2-PSK (AES), clave de 8 a 63 caracteres | es la que piden las placas; con WPA3 solo, la ESP32 no conecta |
| Banda | 2,4 GHz | la ESP32 no tiene radio de 5 GHz |
| Canal | fijo: **1, 6 u 11**, el menos usado en el lugar (hoy usan el 11) | son los únicos que no se superponen; en "automático" puede cambiar en medio de una prueba |
| Ancho de canal | 20 MHz | 40 MHz ocupa dos canales y choca con las redes vecinas |
| Servidor DHCP | activado, rango **192.168.1.100 a 192.168.1.199** | la IP fija 192.168.1.10 tiene que quedar **fuera** del rango, para que el router no se la dé a otro |
| Puerto WAN / Internet | sin conectar | no hace falta Internet |

**Elegir el canal en el lugar** (con la PC conectada a cualquier red WiFi):

```bash
nmcli -f SSID,CHAN,SIGNAL dev wifi list | sort -k2 -n
```

Usar el de 1, 6 u 11 con menos redes y con las señales más débiles.

**Cuidar el router:** etiquetar la fuente ("ROUTER ROBOT, NO DESENCHUFAR") y
no resetearlo de fábrica, porque se pierde todo lo de esta tabla. Ya pasó: el
router desenchufado se ve como "el robot se desconectó".

---

## Parte B: tu PC (una vez por PC)

Supone Ubuntu 24.04 con ROS 2 Jazzy instalado (`echo $ROS_DISTRO` dice `jazzy`).

### B.1 El repo en la rama `robot-completo`

```bash
cd ~ && [ -d LIDiAR ] || git clone https://github.com/EzeMarredo/LIDiAR.git
cd ~/LIDiAR
git switch robot-completo
git pull
```

### B.2 Dependencias

```bash
sudo apt update
sudo apt install -y python3-rosdep avahi-daemon libnss-mdns curl iputils-arping
sudo rosdep init 2>/dev/null; rosdep update
cd ~/LIDiAR/caid2026-LIDiAR_ws
rosdep install --from-paths src --ignore-src -y
```

`avahi-daemon` y `libnss-mdns` son los que resuelven `lidiar-cam.local`.

**YOLO** (detector de cubos y flechas) corre con ONNX Runtime. Con placa NVIDIA:

```bash
pip install --user --break-system-packages "onnxruntime-gpu[cuda,cudnn]"
```

Sin placa NVIDIA, `onnxruntime` a secas (corre en la CPU, más lento).
`--break-system-packages` hace falta porque Ubuntu 24.04 protege el Python del
sistema; con `--user` se instala en tu carpeta y no toca el del sistema.

### B.3 El agente micro-ROS (con Docker)

Es el puente entre la ESP32 y ROS 2. Con Docker no hay que compilarlo:

```bash
sudo apt install -y docker.io
sudo usermod -aG docker $USER      # después cerrar sesión y volver a entrar
docker pull microros/micro-ros-agent:jazzy
```

El launch lo levanta solo con `agent_docker:=true`. Si ya tenés el agente
compilado (`micro_ros_ws`), no hace falta Docker y se lanza sin esa opción.

### B.4 Compilar el workspace

```bash
cd ~/LIDiAR/caid2026-LIDiAR_ws
source /opt/ros/jazzy/setup.bash
colcon build
echo 'source ~/LIDiAR/caid2026-LIDiAR_ws/install/setup.bash' >> ~/.bashrc
echo 'export ROS_DOMAIN_ID=77' >> ~/.bashrc
source ~/.bashrc
```

`ROS_DOMAIN_ID=77` es el dominio que usa el firmware: con otro número la PC no
ve los tópicos del robot.

### B.5 La red de la PC

```bash
cd ~/LIDiAR
./red/configurar_pc.sh
```

Crea en NetworkManager el perfil **LIDIAR-cable**: tu puerto Ethernet con la IP
fija 192.168.1.10. No se activa solo, así en tu casa el cable sigue andando
normal. Tampoco te saca Internet: el perfil no tiene "ruta por defecto", así que
Internet sigue saliendo por tu WiFi.

- **Sin puerto Ethernet:** un adaptador USB-Ethernet y volver a correrlo.
- **Sin cable ni adaptador:** `./red/configurar_pc.sh wifi` (perfil
  **LIDIAR-wifi**, por WiFi con la misma IP). Anda, pero con el doble de tráfico
  por el aire (ver "Cómo es la red").

### B.6 ESP-IDF (solo quien vaya a flashear las placas)

```bash
mkdir -p ~/esp && cd ~/esp
git clone -b v5.5.4 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf && ./install.sh esp32
echo "alias get_idf='. $HOME/esp/esp-idf/export.sh'" >> ~/.bashrc
sudo usermod -aG dialout $USER     # acceso al puerto USB; cerrar sesión y volver a entrar
```

micro-ROS para la ESP32 principal (no está en git):

```bash
source ~/.bashrc && get_idf
cd ~/LIDiAR/caid2026-LIDiAR_esp/esp32_main
git clone -b jazzy https://github.com/micro-ROS/micro_ros_espidf_component.git components/micro_ros_espidf_component
pip install catkin_pkg lark-parser colcon-common-extensions empy==3.3.4
```

El primer `idf.py build` compila micro-ROS y tarda varios minutos.

---

## Parte C: las placas (cuando cambia la red o el firmware)

### C.1 Red y clave

Desde la raíz del repo:

```bash
cd ~/LIDiAR
./red/configurar_placas.sh
```

Pide la clave de LIDIAR dos veces, sin mostrarla, y la escribe en los archivos
locales de las dos placas, con el agente en 192.168.1.10:8888. No hay que tocar
`menuconfig`.

### C.2 ESP32 principal

Por USB, con el robot **quieto en el piso**: el IMU se calibra al arrancar.

```bash
get_idf
cd ~/LIDiAR/caid2026-LIDiAR_esp/esp32_main
idf.py build flash monitor
```

En el monitor tiene que aparecer:

```
WiFi RSSI -55 dBm (canal 11)
Esperando micro-ROS agent en 192.168.1.10:8888...     (hasta que se lanza en la PC)
micro-ROS conectado (domain 77, best effort)
```

RSSI (potencia recibida): mejor que −70 dBm. Salir con `Ctrl+]`.

### C.3 ESP32-CAM

Por USB con la base programadora (ESP32-CAM-MB):

```bash
cd ~/LIDiAR/caid2026-LIDiAR_esp/esp32_cam
idf.py build flash monitor
```

Tiene que aparecer `IP: 192.168.1.1xx (RSSI ..., canal 11)`, `mDNS: lidiar-cam.local`
y `Listo: http://lidiar-cam.local:81/stream`.

---

## Parte D: cada vez que se usa el robot

```bash
# 1. Router prendido (LED de power) y un minuto para que arranque
# 2. Cable de la PC a un puerto LAN del router (no al WAN)
nmcli con up LIDIAR-cable
# 3. Robot prendido, quieto en el piso (ESP32 principal y cámara)
# 4. Revisar la red
cd ~/LIDiAR && ./red/verificar_red.sh
# 5. Lanzar
ros2 launch caid_bringup caid.launch.xml agent_docker:=true monitor:=true
```

`verificar_red.sh` revisa, en el orden en que suelen fallar: la IP de la PC,
que no haya otra red con el mismo rango, que responda el router, que nadie más
tenga la 192.168.1.10, que responda la cámara, que el puerto del agente esté
libre y el `ROS_DOMAIN_ID`. Dice qué hacer en cada caso.

**Verificar que llega todo** (otra terminal):

```bash
ros2 topic hz /ultrasonic                    # ~10 Hz
ros2 topic hz /imu                           # ~20 Hz
ros2 topic hz /camera/image_raw/compressed   # 20 a 28 Hz
```

**Al terminar:** `Ctrl+C` en el launch y `nmcli con down LIDIAR-cable`.

Si se reflashea la ESP32 principal con el launch corriendo, relanzar: el agente
tiene que reiniciarse junto con ella.

---

## Parte E: mirar desde otra PC (opcional)

Un compañero puede seguir la prueba desde su compu sin ser la PC del robot:

1. Conectarse por WiFi a **LIDIAR** como a cualquier red (DHCP, sin IP fija).
2. `export ROS_DOMAIN_ID=77` y el workspace compilado y con `source`.
3. `ros2 topic list`, `ros2 topic echo ...` o el panel:
   `ros2 run caid_teleop nav_monitor`.

ROS 2 descubre los nodos de las otras PCs de la red solo (DDS por multicast).
**No** lanzar `caid.launch.xml` ni otro agente desde esa PC: la cámara atiende
un solo cliente de video, y dos agentes se pelean por la ESP32. Cada PC que mira
suma tráfico por el aire, así que mejor pocas.

---

## Parte F: usar otra red (sin el router)

Por ejemplo, el hotspot de un celular en **2,4 GHz** (en iPhone: "maximizar
compatibilidad").

1. Conectar la PC a esa red.
2. `./red/configurar_placas.sh otra`: pide el nombre de la red, la clave y la
   IP de la PC en esa red, y propone la que tiene ahora.
3. Reflashear **las dos** placas (C.2 y C.3).
4. Si `lidiar-cam.local` no resuelve en esa red:
   `ros2 launch caid_bringup caid.launch.xml cam_host:=<IP de la cámara>`.

Para volver al router: `./red/configurar_placas.sh` y reflashear las dos.

Ojo con las redes de invitados y de la facultad: suelen tener **aislamiento de
clientes** (dejan salir a Internet pero no hablar entre dispositivos) y ahí la
ESP32 conecta pero nunca llega al agente.

---

## Problemas comunes

| Síntoma | Causa probable | Qué hacer |
|---|---|---|
| Monitor de la ESP32: no conecta al WiFi | clave mal, red de 5 GHz o router apagado | `./red/configurar_placas.sh` y reflashear; LED del router |
| `Esperando micro-ROS agent en 192.168.1.10:8888...` sin fin | la PC no tiene esa IP, el launch no corre o firewall | `./red/verificar_red.sh`; si ufw está activo: `sudo ufw allow 8888/udp` |
| `errno 98` al lanzar | quedó un agente viejo corriendo | `docker ps` y `docker stop <id>`, o cerrar la otra terminal |
| `ros2 topic list` no muestra `/ultrasonic` | `ROS_DOMAIN_ID` distinto de 77 en esa terminal | `export ROS_DOMAIN_ID=77` |
| `lidiar-cam.local` no resuelve | cámara apagada o fuera de la red, o falta avahi | monitor de la cámara; `sudo apt install avahi-daemon libnss-mdns`; o `cam_host:=<IP>` |
| Video que se corta | canal saturado o señal débil | cambiar el canal del router (Parte A); acercar el router; RSSI mejor que −70 dBm |
| Datos que se cortan cada tanto | router que se reinicia (fuente floja) o canal automático | LED del router; canal fijo |
| La PC no tiene Internet | el perfil se creó a mano con puerta de enlace | volver a correr `./red/configurar_pc.sh` (crea el perfil sin ruta por defecto) |
| Dos PCs con 192.168.1.10 | dos personas con `LIDIAR-cable` arriba | `nmcli con down LIDIAR-cable` en una |
