#!/usr/bin/env bash
# Prepara ESTA PC para ser la "PC del robot" en la red privada LIDIAR.
#
#   ./red/configurar_pc.sh          perfil "LIDIAR-cable": puerto Ethernet con IP fija 192.168.1.10
#   ./red/configurar_pc.sh wifi     perfil "LIDIAR-wifi": WiFi a la red LIDIAR con IP fija 192.168.1.10
#                                   (solo si la PC no tiene puerto Ethernet ni adaptador USB)
#
# El firmware de la ESP32 principal tiene compilada la IP del agente micro-ROS
# (192.168.1.10): cualquier PC que tenga esa IP en la red del router puede ser
# la PC del robot sin reflashear nada. Una sola a la vez.
#
# Los perfiles NO se activan solos (en otra red el cable tiene que seguir
# andando por DHCP). Para usarlos:  nmcli con up LIDIAR-cable   (o LIDIAR-wifi)
set -euo pipefail

IP="192.168.1.10/24"
ROUTER="192.168.1.1"
MODO="${1:-cable}"

elegir() {   # elegir <tipo>: imprime la interfaz de ese tipo (pregunta si hay varias)
    mapfile -t L < <(nmcli -t -f DEVICE,TYPE device | awk -F: -v t="$1" '$2==t {print $1}')
    if [ "${#L[@]}" -eq 0 ]; then return 1; fi
    if [ "${#L[@]}" -eq 1 ]; then echo "${L[0]}"; return 0; fi
    echo "Hay varias interfaces $1:" >&2
    select d in "${L[@]}"; do [ -n "$d" ] && { echo "$d"; return 0; }; done
}

case "$MODO" in cable|wifi) command -v nmcli >/dev/null || {
    echo "Falta nmcli (NetworkManager)." >&2; exit 1; } ;; esac

case "$MODO" in
    cable)
        NOMBRE="LIDIAR-cable"
        IFACE="$(elegir ethernet)" || {
            echo "Esta PC no tiene puerto Ethernet (o el adaptador USB no está enchufado)." >&2
            echo "Enchufá el adaptador y volvé a correrlo, o usá: $0 wifi" >&2; exit 1; }
        nmcli -t -f NAME con show | grep -qx "$NOMBRE" && nmcli con delete "$NOMBRE" >/dev/null
        nmcli con add type ethernet ifname "$IFACE" con-name "$NOMBRE" \
            ipv4.method manual ipv4.addresses "$IP" ipv4.never-default yes \
            ipv6.method disabled connection.autoconnect no >/dev/null
        ;;
    wifi)
        NOMBRE="LIDIAR-wifi"
        IFACE="$(elegir wifi)" || { echo "No encuentro la placa WiFi." >&2; exit 1; }
        nmcli -t -f NAME con show | grep -qx "$NOMBRE" && nmcli con delete "$NOMBRE" >/dev/null
        # sin la clave: nmcli la pide la primera vez (no queda en el historial ni en 'ps')
        nmcli con add type wifi ifname "$IFACE" con-name "$NOMBRE" ssid LIDIAR \
            wifi-sec.key-mgmt wpa-psk \
            ipv4.method manual ipv4.addresses "$IP" ipv4.never-default yes \
            ipv6.method disabled connection.autoconnect no >/dev/null
        ;;
    -h|--help|*)
        sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
esac

echo "Perfil '$NOMBRE' creado en $IFACE (IP fija ${IP%/*}, sin ruta por defecto:"
echo "si la PC tiene Internet por otra conexión, lo sigue teniendo)."
echo
echo "Cada vez que uses el robot:"
if [ "$MODO" = "wifi" ]; then
    echo "  1. nmcli --ask con up $NOMBRE     # la primera vez pide la clave de LIDIAR"
    echo "  2. ./red/verificar_red.sh"
else
    echo "  1. cable de la PC a un puerto LAN del router (no al WAN/Internet)"
    echo "  2. nmcli con up $NOMBRE"
    echo "  3. ./red/verificar_red.sh"
fi
echo
echo "Para volver a la red normal del cable: nmcli con down $NOMBRE"
echo "(Router esperado en $ROUTER: si el suyo es otro, avisar; la IP del agente cambia.)"
