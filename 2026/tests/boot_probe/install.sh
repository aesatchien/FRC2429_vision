#!/bin/bash
# Installs the boot probe as a service. Run from the repo:
#   sudo bash tests/boot_probe/install.sh
# Remove it later:
#   sudo systemctl disable --now boot-probe && sudo rm /etc/systemd/system/boot-probe.service

set -euo pipefail

if [ "$EUID" -ne 0 ]; then
    echo "Run with sudo:  sudo bash $0"
    exit 1
fi

PROBE_DIR="$(cd "$(dirname "$0")" && pwd)"
PROBE_SCRIPT="$PROBE_DIR/boot_probe.sh"
OWNER="${SUDO_USER:-root}"
RESULTS_DIR="/home/$OWNER/bootprobe"           # on the NVMe, so it survives power pulls
UNIT_FILE="/etc/systemd/system/boot-probe.service"

mkdir -p "$RESULTS_DIR"
chown "$OWNER:" "$RESULTS_DIR"

# The probe starts right away for the current boot; label its "previous boot" as the install.
echo "install" > "$RESULTS_DIR/.clean_shutdown"

cat > "$UNIT_FILE" <<UNIT
[Unit]
Description=Boot probe - did the network come up on this boot?
After=NetworkManager.service

[Service]
# simple + RemainAfterExit: doesn't delay boot, and ExecStop still runs at every clean shutdown.
Type=simple
RemainAfterExit=yes
ExecStart=/bin/bash $PROBE_SCRIPT start $RESULTS_DIR
ExecStop=/bin/bash $PROBE_SCRIPT stop $RESULTS_DIR

[Install]
WantedBy=multi-user.target
UNIT

systemctl daemon-reload
systemctl enable --now boot-probe.service

echo "Installed. Results: $RESULTS_DIR/boots.log  (first line appears within a minute)"
