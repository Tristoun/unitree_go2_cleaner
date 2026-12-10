#!/usr/bin/env bash
# Hotspot Jetson : SSID go2_wifi / mdp pfeECE2027 (override via network.env).
#
# Usage:
#   ~/pfe_ws/scripts/setup_hotspot.sh
#   ~/pfe_ws/scripts/setup_hotspot.sh --apply   # + apply_network --from-hotspot
#
# Le PC se connecte au SSID, récupère une IP 10.42.0.x ; le robot est 10.42.0.1.
# Ensuite côté PC: lidar_dog/ros2_ws/scripts/apply_network.sh --from-hotspot
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
ENV_FILE="${NETWORK_ENV:-$ROOT/config/network.env}"
IFACE="${WIFI_IFACE:-wlan0}"
APPLY=0
[[ "${1:-}" == "--apply" ]] && APPLY=1

if [[ -f "$ENV_FILE" ]]; then
  # shellcheck disable=SC1090
  set -a; source "$ENV_FILE"; set +a
fi

SSID="${HOTSPOT_SSID:-go2_wifi}"
PASS="${HOTSPOT_PASSWORD:-pfeECE2027}"
CONN="${HOTSPOT_CONN:-go2_wifi}"
ROBOT_AP_IP="${HOTSPOT_ROBOT_IP:-10.42.0.1}"

_sudo() {
  if [[ "$(id -u)" -eq 0 ]]; then
    "$@"
  else
    sudo "$@"
  fi
}

echo "[setup_hotspot] SSID=$SSID  conn=$CONN  iface=$IFACE"

# Coupe les clients WiFi / anciens AP sur wlan0
_sudo nmcli device disconnect "$IFACE" 2>/dev/null || true
for c in "ECEBORG CDR" arece topomap-hotspot "$CONN"; do
  _sudo nmcli connection down "$c" 2>/dev/null || true
done
_sudo systemctl stop topomap-hotspot.service 2>/dev/null || true
_sudo systemctl mask topomap-hotspot.service 2>/dev/null || true

# Crée / met à jour le profil AP
if ! nmcli -t -f NAME connection show | grep -qx "$CONN"; then
  echo "[setup_hotspot] create connection $CONN…"
  _sudo nmcli connection add type wifi ifname "$IFACE" con-name "$CONN" autoconnect no ssid "$SSID"
fi

_sudo nmcli connection modify "$CONN" \
  connection.interface-name "$IFACE" \
  connection.autoconnect no \
  802-11-wireless.ssid "$SSID" \
  802-11-wireless.mode ap \
  802-11-wireless.band bg \
  ipv4.method shared \
  ipv4.addresses "${ROBOT_AP_IP}/24" \
  wifi-sec.key-mgmt wpa-psk \
  wifi-sec.psk "$PASS"

echo "[setup_hotspot] activating…"
_sudo nmcli connection up "$CONN" ifname "$IFACE"

sleep 2
echo "[setup_hotspot] OK"
nmcli -t -f DEVICE,STATE,CONNECTION device status | grep -E "wlan|wifi" || true
ip -4 -br addr show "$IFACE" || true

# Met à jour network.env (ROBOT = AP)
if [[ -f "$ENV_FILE" ]]; then
  _tmp="$(mktemp)"
  awk -v rob="$ROBOT_AP_IP" -v ssid="$SSID" -v pass="$PASS" -v conn="$CONN" '
    /^ROBOT_IP=/ { print "ROBOT_IP=" rob; next }
    /^HOTSPOT_SSID=/ { print "HOTSPOT_SSID=" ssid; next }
    /^HOTSPOT_PASSWORD=/ { print "HOTSPOT_PASSWORD=" pass; next }
    /^HOTSPOT_CONN=/ { print "HOTSPOT_CONN=" conn; next }
    /^HOTSPOT_ROBOT_IP=/ { print "HOTSPOT_ROBOT_IP=" rob; next }
    { print }
  ' "$ENV_FILE" > "$_tmp"
  mv "$_tmp" "$ENV_FILE"
  echo "[setup_hotspot] network.env → ROBOT_IP=$ROBOT_AP_IP"
fi

if [[ "$APPLY" -eq 1 ]]; then
  echo "[setup_hotspot] apply_network --from-hotspot…"
  PC_IP="${PC_IP:-}" ROBOT_IP="$ROBOT_AP_IP" "$ROOT/scripts/apply_network.sh" --from-hotspot || \
    "$ROOT/scripts/apply_network.sh" --robot="$ROBOT_AP_IP"
fi

echo
echo "PC: connecte-toi au WiFi '$SSID' (mdp: $PASS)"
echo "    puis:  ros2_ws/scripts/apply_network.sh --from-hotspot"
echo "    (ou PC_IP=<ton_ip> ROBOT_IP=$ROBOT_AP_IP apply_network.sh)"
