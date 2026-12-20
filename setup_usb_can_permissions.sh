#!/usr/bin/env bash
# Install persistent permissions for the robot's USB-CAN adapter.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
RULE_SOURCE="$SCRIPT_DIR/src/usb_can_transport/udev/99-rm-usb-can.rules"
RULE_TARGET="/etc/udev/rules.d/99-rm-usb-can.rules"

if (( EUID != 0 )); then
  exec sudo -- /bin/bash "$SCRIPT_DIR/setup_usb_can_permissions.sh" "$@"
fi

getent group plugdev >/dev/null
install -o root -g root -m 0644 "$RULE_SOURCE" "$RULE_TARGET"
udevadm control --reload-rules
udevadm trigger --action=change --subsystem-match=usb \
  --attr-match=idVendor=1a86 --attr-match=idProduct=55d3
udevadm settle --timeout=10

printf 'USB-CAN permission rule installed: %s\n' "$RULE_TARGET"
printf 'Users in plugdev can access this adapter. Restart the CAN node after applying the rule.\n'
