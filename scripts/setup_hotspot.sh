#!/usr/bin/env bash
# Active le hotspot TopoMap-Go2 (mode AP).
# Usage: ~/setup_hotspot.sh
# Note: le défaut au boot est le WiFi — ce script est manuel / temporaire.
set -euo pipefail

WIFI_CONN="${WIFI_CONN:-ECEBORG CDR}"
HOTSPOT_CONN="${HOTSPOT_CONN:-topomap-hotspot}"
HOTSPOT_SVC="${HOTSPOT_SVC:-topomap-hotspot.service}"

echo "[setup_hotspot] disconnect WiFi client…"
sudo nmcli connection down "$WIFI_CONN" 2>/dev/null || true

echo "[setup_hotspot] enable + start hotspot…"
sudo systemctl unmask "$HOTSPOT_SVC" 2>/dev/null || true
# Ne pas enable au boot (WiFi reste le défaut) — démarrage manuel seulement
sudo nmcli connection modify "$HOTSPOT_CONN" connection.autoconnect no 2>/dev/null || true
sudo nmcli connection up "$HOTSPOT_CONN" || {
  echo "[setup_hotspot] nmcli up failed — try service…"
  sudo systemctl start "$HOTSPOT_SVC"
}

echo "[setup_hotspot] OK (SSID TopoMap-Go2, IP typique 10.42.0.1)"
nmcli -t -f DEVICE,STATE,CONNECTION device status
ip -4 addr show wlan0 || true
