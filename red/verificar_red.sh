#!/usr/bin/env bash
# Revisa la red del robot antes de lanzar (no cambia nada).
#
#   ./red/verificar_red.sh
#   CAM=192.168.1.60 ./red/verificar_red.sh     # cámara por IP si el nombre no resuelve
#
# Para la red LIDIAR. En otra red solo valen los chequeos de la cámara y del puerto.
set -uo pipefail

IP_PC="192.168.1.10"
ROUTER="${ROUTER:-192.168.1.1}"
CAM="${CAM:-lidiar-cam.local}"
ok=0; mal=0
command -v ip >/dev/null || { echo "Falta el comando 'ip' (paquete iproute2)." >&2; exit 1; }
bien()  { printf '  \033[32m✔\033[0m %s\n' "$*"; ok=$((ok + 1)); }
falla() { printf '  \033[31m✘\033[0m %s\n' "$*"; mal=$((mal + 1)); }
nota()  { printf '    %s\n' "$*"; }

echo "1. IP de la PC del robot"
IFACE="$(ip -4 -o addr show | awk -v ip="$IP_PC" '$4 ~ "^"ip"/" {print $2; exit}')"
if [ -n "$IFACE" ]; then
    bien "$IP_PC está en $IFACE"
    [ -d "/sys/class/net/$IFACE/wireless" ] && nota "(por WiFi: anda, pero por cable el video y micro-ROS no compiten por el aire)"
else
    falla "ninguna interfaz tiene $IP_PC"
    nota "cable al router y: nmcli con up LIDIAR-cable   (si no existe: ./red/configurar_pc.sh)"
fi

echo "2. Rutas: que 192.168.1.x salga por la interfaz del router"
n="$(ip -4 route show | awk '$1 ~ /^192\.168\.1\./' | wc -l)"
if [ "$n" -gt 1 ]; then
    falla "hay $n rutas a 192.168.1.x: otra red de esta PC (la de tu casa, por ejemplo) usa el mismo rango"
    nota "los paquetes al robot pueden salir por la interfaz equivocada; desconectá esa red mientras uses el robot"
    ip -4 route show | awk '$1 ~ /^192\.168\.1\./ {print "      " $0}'
else
    bien "una sola ruta a 192.168.1.x"
fi

echo "3. Router ($ROUTER)"
if out="$(ping -c 3 -W 1 -q "$ROUTER" 2>/dev/null)"; then
    bien "responde ($(echo "$out" | awk -F/ '/rtt|round-trip/ {print $5 " ms promedio"}'))"
else
    falla "no responde: ¿router prendido (LED PWR)? ¿cable en un puerto LAN, no en el WAN?"
fi

echo "4. Que nadie más tenga $IP_PC"
if [ -n "$IFACE" ] && command -v arping >/dev/null; then
    if arping -D -q -c 2 -w 3 -I "$IFACE" "$IP_PC" 2>/dev/null; then
        bien "sin duplicados"
    elif [ $? -eq 1 ]; then
        falla "otra PC ya usa $IP_PC: solo una puede ser la PC del robot (nmcli con down LIDIAR-cable en la otra)"
    else
        nota "(no se pudo probar: arping necesita sudo; probá: sudo arping -D -c 2 -I $IFACE $IP_PC)"
    fi
else
    nota "(sin arping: se salta)"
fi

echo "5. ESP32-CAM ($CAM)"
if [ "$CAM" = "lidiar-cam.local" ] && ! getent hosts "$CAM" >/dev/null 2>&1; then
    falla "el nombre $CAM no resuelve (¿prendida? ¿misma red? ¿avahi-daemon corriendo?)"
    nota "probá con la IP del monitor serie: CAM=192.168.1.xx ./red/verificar_red.sh"
else
    code="$(curl -s -m 3 -o /dev/null -w '%{http_code}' "http://$CAM/" 2>/dev/null || true)"
    if [ -n "$code" ] && [ "$code" != "000" ]; then
        bien "responde por HTTP ($(getent hosts "$CAM" 2>/dev/null | awk '{print $1}'))"
    else
        falla "no responde por HTTP: ¿prendida y en la red? (el monitor serie dice la IP)"
    fi
fi

echo "6. Puerto del agente micro-ROS (UDP 8888)"
if ss -uln 2>/dev/null | awk '{print $4}' | grep -qE '[:.]8888$'; then
    nota "ya hay algo escuchando en 8888: si no es el launch que querés, cerrá el agente viejo"
    nota "(docker ps / docker stop <id>, o la otra terminal); si no, el launch da errno 98"
else
    bien "libre (el launch levanta el agente)"
fi
if systemctl is-active --quiet ufw 2>/dev/null; then
    nota "firewall ufw activo: tiene que dejar pasar UDP 8888 (agente) y 5353 (nombres .local):"
    nota "sudo ufw allow 8888/udp && sudo ufw allow 5353/udp"
fi

echo "7. ROS_DOMAIN_ID"
if [ "${ROS_DOMAIN_ID:-}" = "77" ]; then
    bien "77 (el del firmware)"
else
    falla "es '${ROS_DOMAIN_ID:-sin definir}': en cada terminal  export ROS_DOMAIN_ID=77  (o agregarlo al ~/.bashrc)"
    nota "(el launch lo fija solo para sus nodos; lo necesitás para ros2 topic list y compañía)"
fi

echo
if [ "$mal" -eq 0 ]; then
    echo "Todo bien ($ok chequeos). Siguiente: ros2 launch caid_bringup caid.launch.xml"
else
    echo "$mal problema(s). Arreglalos antes de lanzar: el robot no va a aparecer o se va a cortar."
fi
exit "$mal"
