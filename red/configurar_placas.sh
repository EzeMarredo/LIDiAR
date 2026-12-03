#!/usr/bin/env bash
# Configura la red WiFi de las dos placas del robot sin guardar claves en git.
#
#   ./red/configurar_placas.sh          red privada LIDIAR (router): pide solo la clave
#   ./red/configurar_placas.sh otra     otra red (hotspot, casa): pide nombre, clave e IP de la PC
#
# Escribe (los tres archivos están en .gitignore):
#   esp32_main/sdkconfig.defaults.local   red, clave e IP del agente micro-ROS
#   esp32_main/sdkconfig                  lo mismo, si ya existe (es el que usa el build)
#   esp32_cam/main/wifi_secrets.h         red y clave de la cámara
# Después hay que compilar y flashear las dos placas (lo indica al terminar).
set -euo pipefail

RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ESP="$RAIZ/caid2026-LIDiAR_esp"
[ -d "$ESP/esp32_main" ] && [ -d "$ESP/esp32_cam" ] || {
    echo "No encuentro $ESP/esp32_main y esp32_cam: correlo desde el repo LIDiAR." >&2; exit 1; }

valida_ip() {
    [[ "$1" =~ ^([0-9]{1,3})\.([0-9]{1,3})\.([0-9]{1,3})\.([0-9]{1,3})$ ]] || return 1
    for o in "${BASH_REMATCH[@]:1}"; do [ "$o" -le 255 ] || return 1; done
}

MODO="${1:-lidiar}"
case "$MODO" in
    lidiar)
        SSID="LIDIAR"
        IP_PC="192.168.1.10"          # IP fija de la PC del robot en la red del router
        CAM_IP="192.168.1.60"         # IP fija de la ESP32-CAM (fuera del DHCP 100-199)
        CAM_GW="192.168.1.1"
        ;;
    otra)
        read -rp "Nombre de la red (SSID, 2,4 GHz): " SSID
        # IP con la que esta PC sale a esa red (tiene que estar conectada a ella ahora)
        # (|| true: en una red sin Internet no hay ruta y, con set -e, abortaría)
        SUG="$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for (i=1;i<NF;i++) if ($i=="src") print $(i+1)}' || true)"
        [ -n "$SUG" ] || SUG="$(hostname -I 2>/dev/null | awk '{print $1}' || true)"
        read -rp "IP de la PC que va a correr el agente [${SUG:-?}]: " IP_PC
        IP_PC="${IP_PC:-$SUG}"
        CAM_IP=""                     # otra red: la camara pide IP por DHCP
        CAM_GW=""
        ;;
    -h|--help|*)
        sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
esac

[ -n "$SSID" ] && [ "${#SSID}" -le 32 ] || { echo "SSID vacío o de más de 32 caracteres." >&2; exit 1; }
valida_ip "$IP_PC" || { echo "IP inválida: '$IP_PC'." >&2; exit 1; }

read -rsp "Clave de la red '$SSID' (no se muestra): " CLAVE; echo
read -rsp "Repetila: " CLAVE2; echo
[ "$CLAVE" == "$CLAVE2" ] || { echo "Las claves no coinciden." >&2; exit 1; }
if [ -z "$CLAVE" ]; then
    read -rp "Clave vacía (red abierta). ¿Seguro? [s/N] " r; [[ "$r" =~ ^[sS]$ ]] || exit 1
elif [ "${#CLAVE}" -lt 8 ] || [ "${#CLAVE}" -gt 63 ]; then
    echo "Una clave WPA2 tiene entre 8 y 63 caracteres (tiene ${#CLAVE})." >&2; exit 1
fi

# La clave va por variable de entorno (no como argumento: se vería en 'ps')
SSID="$SSID" CLAVE="$CLAVE" IP_PC="$IP_PC" ESP="$ESP" CAM_IP="$CAM_IP" CAM_GW="$CAM_GW" python3 - <<'PY'
import os, re

esp, ssid, clave, ip = (os.environ[k] for k in ('ESP', 'SSID', 'CLAVE', 'IP_PC'))

def esc(s):                       # string de Kconfig / C: escapar \ y "
    return s.replace('\\', '\\\\').replace('"', '\\"')

claves = {
    'CONFIG_ESP_WIFI_SSID': f'"{esc(ssid)}"',
    'CONFIG_ESP_WIFI_PASSWORD': f'"{esc(clave)}"',
    'CONFIG_MICRO_ROS_AGENT_IP': f'"{ip}"',
    'CONFIG_MICRO_ROS_AGENT_PORT': '"8888"',
}

def escribir_privado(ruta, texto):
    fd = os.open(ruta, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'w') as f:
        f.write(texto)
    os.chmod(ruta, 0o600)

main = os.path.join(esp, 'esp32_main')
escribir_privado(os.path.join(main, 'sdkconfig.defaults.local'),
                 '# Generado por red/configurar_placas.sh. En .gitignore: NO subir.\n'
                 + ''.join(f'{k}={v}\n' for k, v in claves.items()))

# sdkconfig manda sobre los defaults si ya existe: actualizarlo también
sdk = os.path.join(main, 'sdkconfig')
if os.path.exists(sdk):
    texto = open(sdk).read()
    for k, v in claves.items():
        linea = f'{k}={v}'
        patron = re.compile(rf'^(# )?{k}(=.*| is not set)$', re.M)
        if patron.search(texto):
            texto = patron.sub(lambda m: linea, texto, count=1)
        else:
            texto += linea + '\n'
    escribir_privado(sdk, texto)

# ESP32-CAM: conservar CAM_HOSTNAME si alguien lo había cambiado
cam = os.path.join(esp, 'esp32_cam', 'main', 'wifi_secrets.h')
host = ''
if os.path.exists(cam):
    m = re.search(r'^\s*#define\s+CAM_HOSTNAME\s+.*$', open(cam).read(), re.M)
    host = m.group(0) + '\n' if m else ''
escribir_privado(cam, '// Generado por red/configurar_placas.sh. En .gitignore: NO subir.\n'
                 f'#define WIFI_SSID     "{esc(ssid)}"\n'
                 f'#define WIFI_PASSWORD "{esc(clave)}"\n' + host +
                 f'#define CAM_STATIC_IP "{os.environ["CAM_IP"]}"   // "" = DHCP\n'
                 f'#define CAM_GATEWAY   "{os.environ["CAM_GW"] or "192.168.1.1"}"\n'
                 '#define CAM_NETMASK   "255.255.255.0"\n')
PY

cat <<FIN

Listo (la clave no se guardó en ningún archivo de git):
  ESP32 principal: red '$SSID', agente micro-ROS en $IP_PC:8888
  ESP32-CAM:       red '$SSID', ${CAM_IP:+IP fija $CAM_IP y }lidiar-cam.local

Ahora compilar y flashear LAS DOS placas (una por vez, por USB):
  get_idf
  cd "$ESP/esp32_main" && idf.py build flash monitor     # robot quieto en el piso (calibra el IMU)
  cd "$ESP/esp32_cam"  && idf.py build flash monitor     # anotar la IP que muestra
FIN
