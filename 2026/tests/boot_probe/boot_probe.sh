#!/bin/bash
# Boot probe - writes one line per boot to boots.log saying:
#   - how the PREVIOUS boot ended: clean (reboot/poweroff) or a power pull
#   - whether the network came up on THIS boot, and if not, which layer failed
# Results go to the NVMe (not /var/log, which is in RAM on Orange Pi images) and are synced,
# so they survive power pulls.
#
# Run by boot-probe.service (see install.sh):
#   boot_probe.sh start <results_dir>    at boot
#   boot_probe.sh stop  <results_dir>    at a clean shutdown/reboot (never runs on a power pull)

ACTION="$1"
RESULTS_DIR="$2"

IFACE="enP3p49s0"            # the RTL8125 2.5GbE port
PCIE_NODE="fe180000.pcie"    # PCIe controller the RTL8125 is attached to
PING_TARGET="10.24.29.2"     # something that's always on (roboRIO); change if testing on a bench
SETTLE_SECONDS=45            # a good boot has link at ~13 s, so 45 s is plenty

LOG_FILE="$RESULTS_DIR/boots.log"
CLEAN_MARKER="$RESULTS_DIR/.clean_shutdown"
COUNTER_FILE="$RESULTS_DIR/.boot_count"
AUTO_REBOOT_FILE="$RESULTS_DIR/auto_reboots_left"

mkdir -p "$RESULTS_DIR"

# ---------------- Clean shutdown: leave a marker for the next boot ----------------
if [ "$ACTION" = "stop" ]; then
    # Note whether the vision code asked for this reboot (after repeated camera failures).
    VISION_ASKED="no"
    if journalctl -b -u runCamera --no-pager 2>/dev/null | grep -q "VISION AUTO-REBOOT"; then
        VISION_ASKED="yes"
    fi
    echo "vision_reboot=$VISION_ASKED" > "$CLEAN_MARKER"
    sync
    exit 0
fi

# ---------------- Boot ----------------

# 1. How did the previous boot end? No marker = it never shut down cleanly = power pull.
if [ -f "$CLEAN_MARKER" ]; then
    PREVIOUS_END="clean($(cat "$CLEAN_MARKER"))"
    rm -f "$CLEAN_MARKER"
else
    PREVIOUS_END="POWER-PULL"
fi
sync

# Boot number (the clock isn't synced on the robot network, so don't trust dates for order).
LAST_COUNT="$(cat "$COUNTER_FILE" 2>/dev/null || echo 0)"
BOOT_NUMBER=$((LAST_COUNT + 1))
echo "$BOOT_NUMBER" > "$COUNTER_FILE"

# 2. Give the network time to come up.
UPTIME_SECONDS="$(cut -d. -f1 /proc/uptime)"
if [ "$UPTIME_SECONDS" -lt "$SETTLE_SECONDS" ]; then
    sleep $((SETTLE_SECONDS - UPTIME_SECONDS))
fi

# 3. Check each layer, bottom to top.

# PCIe: did the link to the network chip train?
if journalctl -k -b --no-pager | grep -q "$PCIE_NODE: PCIe Link up"; then
    PCIE="up"
else
    PCIE="DOWN"
fi

# Driver: did the kernel create the network interface?
if [ -e "/sys/class/net/$IFACE" ]; then
    NIC="present"
else
    NIC="MISSING"
fi

# Cable: is there an Ethernet link (carrier=1) and at what speed?
CARRIER="$(cat "/sys/class/net/$IFACE/carrier" 2>/dev/null || echo "?")"
SPEED="$(cat "/sys/class/net/$IFACE/speed" 2>/dev/null || echo "?")"

# NetworkManager: did the static IP get assigned?
IP="$(ip -4 -o addr show dev "$IFACE" 2>/dev/null | awk '{print $4}')"

# Robot network: can we reach the ping target?
if ping -c 2 -W 1 "$PING_TARGET" > /dev/null 2>&1; then
    PING="ok"
else
    PING="FAIL"
fi

# Seconds after boot that the cable link came up (from NetworkManager's log; "none" if never).
LINK_LINE="$(journalctl -b -u NetworkManager -o short-monotonic --no-pager | grep "($IFACE): carrier: link connected" | head -n 1)"
LINK_TIME="$(echo "$LINK_LINE" | cut -d']' -f1 | tr -d '[ ')"

# Did ext4 have to repair the filesystem (a sign of an unclean power-off)?
FS_RECOVERY="$(journalctl -k -b --no-pager | grep -ciE "EXT4-fs.*(recover|orphan)")"

# 4. One-word verdict: the lowest layer that failed.
if [ "$PING" = "ok" ]; then
    RESULT="OK"
elif [ "$PCIE" = "DOWN" ] || [ "$NIC" = "MISSING" ]; then
    RESULT="FAIL-pcie-or-nic"
elif [ "$CARRIER" != "1" ]; then
    RESULT="FAIL-no-link"
elif [ -z "$IP" ]; then
    RESULT="FAIL-no-ip"
else
    RESULT="FAIL-ping"
fi

# 5. Write the line.
NOW="$(date '+%F %T')"
LINE="#$BOOT_NUMBER  $RESULT  prev=$PREVIOUS_END  pcie=$PCIE nic=$NIC carrier=$CARRIER speed=$SPEED ip=${IP:-none} ping=$PING link_at_s=${LINK_TIME:-none} fs_recovery=$FS_RECOVERY  [$NOW]"
echo "$LINE" >> "$LOG_FILE"

# On a failure, save the full details for that boot.
if [ "$RESULT" != "OK" ]; then
    DETAIL_FILE="$RESULTS_DIR/boot-$BOOT_NUMBER-$RESULT.txt"
    {
        echo "$LINE"
        echo "=== lspci ===";            lspci
        echo "=== ip addr ===";          ip addr
        echo "=== nmcli device ===";     nmcli device
        echo "=== kernel log ===";       journalctl -k -b --no-pager -o short-monotonic
        echo "=== NetworkManager log ==="; journalctl -b -u NetworkManager --no-pager -o short-monotonic
    } > "$DETAIL_FILE" 2>&1
fi

# Let the normal user read/edit the results (this script runs as root).
chown -R --reference="$RESULTS_DIR" "$RESULTS_DIR"
sync

# 6. Optional unattended clean-reboot test:  echo 10 > ~/bootprobe/auto_reboots_left
if [ -f "$AUTO_REBOOT_FILE" ]; then
    REBOOTS_LEFT="$(cat "$AUTO_REBOOT_FILE")"
    if [ "$REBOOTS_LEFT" -gt 0 ]; then
        echo $((REBOOTS_LEFT - 1)) > "$AUTO_REBOOT_FILE"
        sync
        systemctl --no-block reboot
    fi
fi
