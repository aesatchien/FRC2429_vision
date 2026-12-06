#!/bin/bash
# Turn the onboard Bluetooth off (competition) or back on, then reboot.
#   bash bt_power.sh off
#   bash bt_power.sh on
# (The aliases stopbt / startbt call this.)

set -euo pipefail

ACTION="${1:-}"
BLACKLIST_FILE="/etc/modprobe.d/disable-bluetooth.conf"
BT_SERVICE="ap6256s-bluetooth.service"     # Orange Pi 5 Pro (Ubuntu 24.04) firmware loader

BOARD=""
if [ -r /proc/device-tree/model ]; then
    BOARD="$(tr -d '\0' < /proc/device-tree/model)"
fi

# The Pi's config.txt moved to /boot/firmware in Bookworm.
if [ -f /boot/firmware/config.txt ]; then
    PI_CONFIG="/boot/firmware/config.txt"
else
    PI_CONFIG="/boot/config.txt"
fi

has_bt_service() {
    systemctl list-unit-files "$BT_SERVICE" > /dev/null 2>&1
}

case "$ACTION" in
    off)
        if [[ "$BOARD" == *"Raspberry Pi"* ]]; then
            # Firmware switch: the Bluetooth chip is never started.
            if ! grep -qx "dtoverlay=disable-bt" "$PI_CONFIG"; then
                echo "dtoverlay=disable-bt" | sudo tee -a "$PI_CONFIG" > /dev/null
            fi
            echo "dtoverlay=disable-bt is set in $PI_CONFIG"
        else
            # Other boards: the Bluetooth core is usually built into the kernel, so stop the
            # firmware loader, block the chip drivers, and block the radio.
            # (rfkill state is saved across reboots by systemd-rfkill.)
            if has_bt_service; then
                sudo systemctl disable --now "$BT_SERVICE" || true
            fi
            printf 'blacklist hci_uart\nblacklist btbcm\nblacklist btsdio\n' | sudo tee "$BLACKLIST_FILE" > /dev/null
            sudo rfkill block bluetooth || true
            echo "Bluetooth blocked (service, drivers, radio)."
        fi
        ;;
    on)
        if [ -f "$PI_CONFIG" ]; then
            sudo sed -i '/^dtoverlay=disable-bt$/d' "$PI_CONFIG"
        fi
        sudo rm -f "$BLACKLIST_FILE"
        sudo rfkill unblock bluetooth || true
        if has_bt_service; then
            # Image bug: this service never finishes starting (quoted "&" in its unit), so systemd
            # shows it "activating" forever and apt upgrades hang on it. Turn Bluetooth off again
            # before running apt upgrade.
            sudo systemctl enable "$BT_SERVICE"
        fi
        echo "Bluetooth blocks removed."
        ;;
    *)
        echo "Usage: bash $0 off|on"
        exit 1
        ;;
esac

echo "Rebooting..."
sudo reboot
