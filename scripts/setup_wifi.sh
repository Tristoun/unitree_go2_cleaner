#!/usr/bin/env bash
# Connecte le Jetson au WiFi ECEBORG CDR (défaut recommandé).
# Usage: ~/setup_wifi.sh
set -euo pipefail

WIFI_CONN="${WIFI_CONN:-ECEBORG CDR}"
HOTSPOT_CONN="${HOTSPOT_CONN:-topomap-hotspot}"
HOTSPOT_SVC="${HOTSPOT_SVC:-topomap-hotspot.service}"

echo "[setup_wifi] stop hotspot service + AP…"
sudo systemctl stop "$HOTSPOT_SVC" 2>/dev/null || true
sudo systemctl disable "$HOTSPOT_SVC" 2>/dev/null || true
sudo systemctl mask "$HOTSPOT_SVC" 2>/dev/null || true
sudo nmcli connection down "$HOTSPOT_CONN" 2>/dev/null || true
sudo nmcli connection modify "$HOTSPOT_CONN" connection.autoconnect no 2>/dev/null || true

echo "[setup_wifi] connect '$WIFI_CONN'…"
sudo nmcli connection modify "$WIFI_CONN" connection.autoconnect yes connection.autoconnect-priority 100
sudo nmcli device wifi rescan 2>/dev/null || true
sleep 1
sudo nmcli connection up "$WIFI_CONN"

echo "[setup_wifi] OK"
nmcli -t -f DEVICE,STATE,CONNECTION device status
ip -4 addr show wlan0 || true
