#!/usr/bin/env bash
# Propage PC_IP / ROBOT_IP depuis config/network.env vers launch, nodes, cyclone, install/.
#
# Usage:
#   ~/pfe_ws/scripts/apply_network.sh
#   PC_IP=10.42.0.42 ROBOT_IP=10.42.0.1 ~/pfe_ws/scripts/apply_network.sh
#   ~/pfe_ws/scripts/apply_network.sh --from-hotspot   # ROBOT=HOTSPOT_ROBOT_IP, PC auto si possible
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
ENV_FILE="${NETWORK_ENV:-$ROOT/config/network.env}"

if [[ ! -f "$ENV_FILE" ]]; then
  echo "ERREUR: $ENV_FILE introuvable" >&2
  exit 1
fi

# Overrides CLI / env (PC_IP=… ./apply_network.sh) — avant source, sinon network.env écrase
_OV_PC="${PC_IP-}"
_OV_ROBOT="${ROBOT_IP-}"
_HAD_PC=0
_HAD_ROBOT=0
[[ -n "${PC_IP+x}" ]] && _HAD_PC=1
[[ -n "${ROBOT_IP+x}" ]] && _HAD_ROBOT=1

# shellcheck disable=SC1090
set -a
source "$ENV_FILE"
set +a

FROM_HOTSPOT=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --from-hotspot) FROM_HOTSPOT=1; shift ;;
    --pc=*) PC_IP="${1#*=}"; _HAD_PC=1; shift ;;
    --robot=*) ROBOT_IP="${1#*=}"; _HAD_ROBOT=1; shift ;;
    *) echo "option inconnue: $1" >&2; exit 1 ;;
  esac
done

# Restaure les overrides passés en préfixe d'env (sauf si --pc/--robot déjà vu)
if [[ "$_HAD_PC" -eq 1 && -n "${_OV_PC}" ]]; then
  PC_IP="$_OV_PC"
fi
if [[ "$_HAD_ROBOT" -eq 1 && -n "${_OV_ROBOT}" ]]; then
  ROBOT_IP="$_OV_ROBOT"
fi

if [[ "$FROM_HOTSPOT" -eq 1 ]]; then
  if [[ "$_HAD_ROBOT" -eq 0 ]]; then
    ROBOT_IP="${HOTSPOT_ROBOT_IP:-10.42.0.1}"
  fi
  # IP locale sur le subnet hotspot si on tourne déjà dessus
  _local="$(ip -4 -o addr show scope global 2>/dev/null | awk '/10\.42\.0\./ {print $4; exit}' | cut -d/ -f1 || true)"
  if [[ "$_HAD_PC" -eq 0 && -n "${_local:-}" && "$_local" != "$ROBOT_IP" ]]; then
    PC_IP="$_local"
  fi
fi

: "${PC_IP:?PC_IP manquant}"
: "${ROBOT_IP:?ROBOT_IP manquant}"

# Refuse les placeholders type 10.42.0.XX (cassent le DNS / UDP)
if [[ "$PC_IP" == *XX* || "$PC_IP" == *xx* || "$ROBOT_IP" == *XX* || "$ROBOT_IP" == *xx* ]]; then
  echo "ERREUR: IP placeholder invalide (ex. 10.42.0.XX)." >&2
  echo "  Utilise l'IP réelle du PC, ex.:" >&2
  echo "  PC_IP=10.42.0.199 ROBOT_IP=10.42.0.1 $0" >&2
  exit 1
fi
if ! [[ "$PC_IP" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ && "$ROBOT_IP" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
  echo "ERREUR: PC_IP/ROBOT_IP doivent être des IPv4 (reçu PC=$PC_IP ROBOT=$ROBOT_IP)" >&2
  exit 1
fi

echo "[apply_network] PC_IP=$PC_IP  ROBOT_IP=$ROBOT_IP"
echo "[apply_network] env=$ENV_FILE"

# Persiste dans network.env
_tmp="$(mktemp)"
awk -v pc="$PC_IP" -v rob="$ROBOT_IP" '
  /^PC_IP=/ { print "PC_IP=" pc; next }
  /^ROBOT_IP=/ { print "ROBOT_IP=" rob; next }
  { print }
' "$ENV_FILE" > "$_tmp"
mv "$_tmp" "$ENV_FILE"

_replace_pc() {
  local f="$1"
  [[ -f "$f" ]] || return 0
  # Remplace toute valeur entre guillemets (IP ou placeholder 10.42.0.XX)
  sed -i -E \
    -e "s/(\"pc_ip\"[[:space:]]*:[[:space:]]*\")([^\"]+)(\")/\1${PC_IP}\3/g" \
    -e "s/(\"status_host\"[[:space:]]*:[[:space:]]*\")([^\"]+)(\")/\1${PC_IP}\3/g" \
    -e "s/(\"gui_host\"[[:space:]]*:[[:space:]]*\")([^\"]+)(\")/\1${PC_IP}\3/g" \
    -e "s/(declare_parameter\(['\"]pc_ip['\"],[[:space:]]*['\"])([^'\"]+)(['\"])/\1${PC_IP}\3/g" \
    -e "s/(p\([\"']pc_ip[\"'],[[:space:]]*[\"'])([^\"']+)([\"'])/\1${PC_IP}\3/g" \
    -e "s/(p\([\"']status_host[\"'],[[:space:]]*[\"'])([^\"']+)([\"'])/\1${PC_IP}\3/g" \
    -e "s/(p\([\"']gui_host[\"'],[[:space:]]*[\"'])([^\"']+)([\"'])/\1${PC_IP}\3/g" \
    -e "s/(Peer address=\")([^\"]+)(\")/\1${PC_IP}\3/g" \
    "$f"
}

# Sur le robot, les peers cyclone pointent vers le PC.
# NetworkInterface address dans *_host.xml = PC (fichier miroir).
_replace_files() {
  local base="$1"
  [[ -d "$base" ]] || return 0
  local f
  while IFS= read -r f; do
    [[ -n "$f" ]] || continue
    _replace_pc "$f"
    echo "  updated $f"
  done < <(find "$base" -type f \( -name '*.py' -o -name '*.xml' -o -name '*.yaml' -o -name '*.yml' \) \
    ! -path '*/HesaiLidar*' ! -path '*/__pycache__*' ! -path '*/build/*' -print0 \
    | xargs -0 grep -lE 'pc_ip|status_host|gui_host|Peer address' 2>/dev/null || true)
}

echo "[apply_network] src/"
_replace_files "$ROOT/src"
echo "[apply_network] install/ (si présent)"
_replace_files "$ROOT/install"
echo "[apply_network] scripts/*.xml"
for f in "$ROOT"/scripts/cyclonedds_*.xml; do
  [[ -f "$f" ]] || continue
  if [[ "$(basename "$f")" == *host* ]]; then
    sed -i -E \
      -e "s/(NetworkInterface address=\")([^\"]+)(\")/\1${PC_IP}\3/g" \
      -e "s/(Peer address=\")([^\"]+)(\")/\1${ROBOT_IP}\3/g" \
      "$f"
  else
    # robot xml : Peer = PC
    sed -i -E "s/(Peer address=\")([^\"]+)(\")/\1${PC_IP}\3/g" "$f"
  fi
  echo "  updated $f"
done

# Purge pyc pour forcer reload
find "$ROOT/install" -type d -name __pycache__ \( -path '*go2_*' \) -exec rm -rf {} + 2>/dev/null || true

echo "[apply_network] OK — relance bringup / nodes pour prendre effet"
echo "  PC_IP=$PC_IP  ROBOT_IP=$ROBOT_IP"
