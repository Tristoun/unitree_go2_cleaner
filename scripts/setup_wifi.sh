#!/usr/bin/env bash
# Repasse wlan0 en client WiFi (coupe le hotspot go2_wifi).
#
# Usage:
#   ~/pfe_ws/scripts/setup_wifi.sh              # SSID=arece par défaut
#   ~/pfe_ws/scripts/setup_wifi.sh "ECEBORG CDR"
#   WIFI_SSID=arece WIFI_PASS='arece>borg' ~/pfe_ws/scripts/setup_wifi.sh
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
ENV_FILE="${NETWORK_ENV:-$ROOT/config/network.env}"
IFACE="${WIFI_IFACE:-wlan0}"

if [[ -f "$ENV_FILE" ]]; then
  # shellcheck disable=SC1090
  set -a; source "$ENV_FILE"; set +a
fi

SSID="${1:-${WIFI_SSID:-arece}}"
PASS="${WIFI_PASS:-arece>borg}"
HOTSPOT_CONN="${HOTSPOT_CONN:-go2_wifi}"

_sudo() {
  if [[ "$(id -u)" -eq 0 ]]; then "$@"; else sudo "$@"; fi
}

echo "[setup_wifi] stop hotspot $HOTSPOT_CONN…"
_sudo nmcli connection down "$HOTSPOT_CONN" 2>/dev/null || true
_sudo nmcli connection modify "$HOTSPOT_CONN" connection.autoconnect no 2>/dev/null || true
_sudo systemctl stop topomap-hotspot.service 2>/dev/null || true
_sudo systemctl mask topomap-hotspot.service 2>/dev/null || true

echo "[setup_wifi] connect '$SSID'…"
_sudo nmcli device wifi rescan 2>/dev/null || true
sleep 1
if ! _sudo nmcli device wifi connect "$SSID" password "$PASS" ifname "$IFACE"; then
  _sudo nmcli connection up "$SSID" ifname "$IFACE" || \
    _sudo nmcli connection up id "$SSID" || true
fi

sleep 2
echo "[setup_wifi] OK"
nmcli -t -f DEVICE,STATE,CONNECTION device status | grep -E "wlan|wifi" || true
ip -4 -br addr show "$IFACE" || true

WLAN_IP="$(ip -4 -o addr show "$IFACE" 2>/dev/null | awk '{print $4; exit}' | cut -d/ -f1 || true)"
if [[ -n "${WLAN_IP:-}" ]]; then
  echo "[setup_wifi] tip: ROBOT_IP=$WLAN_IP — puis scripts/apply_network.sh --robot=$WLAN_IP --pc=<IP_PC>"
fi
