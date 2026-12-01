#!/usr/bin/env bash
# One-time installation. Run a local copy as root on each participating machine.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[[ $EUID -eq 0 ]] || { echo 'Usage: sudo scripts/install_ros_network.sh' >&2; exit 2; }
command -v iw >/dev/null || { echo 'Install iw first.' >&2; exit 2; }
command -v visudo >/dev/null || { echo 'Install sudo first.' >&2; exit 2; }
install -o root -g root -m 0755 "$ROOT_DIR/integration/network/worm-network-prepare" /usr/local/sbin/worm-network-prepare
# The helper detects interfaces itself and rejects arguments.
sudoers_tmp="$(mktemp)"
trap 'unlink "$sudoers_tmp"' EXIT
printf '%%sudo ALL=(root) NOPASSWD: /usr/local/sbin/worm-network-prepare ""\n' > "$sudoers_tmp"
# Some vehicle images authorize wheeltec individually; it is not in group sudo.
network_user="${SUDO_USER:-root}"
if [[ "$network_user" != root ]]; then
  [[ "$network_user" =~ ^[a-z_][a-z0-9_-]*$ ]] || { echo 'Invalid invoking user' >&2; exit 2; }
  printf '%s ALL=(root) NOPASSWD: /usr/local/sbin/worm-network-prepare ""\n' "$network_user" >> "$sudoers_tmp"
fi
visudo -cf "$sudoers_tmp"
install -o root -g root -m 0440 "$sudoers_tmp" /etc/sudoers.d/worm-network
if [[ -d /etc/NetworkManager ]]; then
  install -d -m 0755 /etc/NetworkManager/conf.d /etc/NetworkManager/dispatcher.d
  printf '[connection]\nwifi.powersave=2\n' > /etc/NetworkManager/conf.d/99-worm-network.conf
  # Per-connection settings override the default; update Wi-Fi profiles only.
  # This saves profile configuration and does not reconnect active interfaces.
  while IFS=: read -r uuid type; do
    if [[ "$type" == 802-11-wireless || "$type" == wifi ]]; then
      nmcli connection modify uuid "$uuid" 802-11-wireless.powersave 2
    fi
  done < <(nmcli -t -f UUID,TYPE connection show)
  cat > /etc/NetworkManager/dispatcher.d/99-worm-network <<'DISPATCH'
#!/bin/sh
case "$2" in
  up) /usr/local/sbin/worm-network-prepare ;;
esac
DISPATCH
  chmod 0755 /etc/NetworkManager/dispatcher.d/99-worm-network
fi
/usr/local/sbin/worm-network-prepare
