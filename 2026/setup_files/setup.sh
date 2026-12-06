#!/bin/bash
# FRC 2429 vision coprocessor setup - Raspberry Pi 4/5 and Orange Pi 5 / 5 Pro.
# Works on Raspberry Pi OS Bookworm/Trixie and Ubuntu 22.04/24.04
# (incl. the Joshua-Riek ubuntu-rockchip 24.04 server image; log in as ubuntu, then make an orangepi user).
# Safe to run again at any time; every step checks before it changes anything.
#
#   1. Clone the repo, then run as your normal user (NOT with sudo):
#          bash setup_files/setup.sh
#   2. Name the board and give it its robot IP:
#          sudo bash setup_files/set_identity.sh <hostname> <ip>
#   3. sudo reboot

set -euo pipefail   # stop on the first error, unset variable, or failed pipe

# Keep a copy of everything this script prints in ~/logs/setup_<date>.log
mkdir -p "$HOME/logs"
SETUP_LOG="$HOME/logs/setup_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee -a "$SETUP_LOG") 2>&1
echo "Logging to $SETUP_LOG"

# --- Paths: worked out from where this script lives, so no /home/pi assumptions ---
SETUP_DIR="$(cd "$(dirname "$0")" && pwd)"    # .../2026/setup_files
REPO_DIR="$(dirname "$SETUP_DIR")"             # .../2026
RUN_USER="$(id -un)"                           # the user the service will run as
VENV_DIR="$HOME/robo2025"                      # name kept so existing Pis keep working (also in runCamera)
PYENV_PY_VERSION="3.11.12"                     # only used when the system Python is too old
DEFAULT_IP="10.24.29.13"                       # placeholder; set_identity.sh sets the real one

log() {
    echo -e "\n\033[1;32m[SETUP] $1\033[0m"
}

# --- Must not be root: $HOME and the service user would both be wrong ---
if [ "$EUID" -eq 0 ]; then
    echo "Run as your normal user, not with sudo. The script asks for sudo when it needs it."
    exit 1
fi

detect_system() {
    log "Detecting board and OS..."
    . /etc/os-release                          # sets ID (debian/ubuntu) and VERSION_CODENAME
    BOARD="unknown"
    if [ -r /proc/device-tree/model ]; then
        BOARD="$(tr -d '\0' < /proc/device-tree/model)"   # e.g. "Raspberry Pi 5 Model B Rev 1.0"
    fi
    echo "Board: $BOARD"
    echo "OS:    ${ID:-?} ${VERSION_CODENAME:-?}"
    echo "User:  $RUN_USER    Repo: $REPO_DIR"
}

check_internet() {
    log "Checking internet..."
    # Fetch a web page instead of ping: many school networks block ping.
    if curl -sfI --max-time 10 https://pypi.org > /dev/null; then
        echo "Internet is reachable."
    else
        echo "ERROR: cannot reach pypi.org. Connect via Ethernet or Wi-Fi and try again."
        exit 1
    fi
}

# NEEDRESTART_MODE=l: on Ubuntu, apt's needrestart only LISTS services that need a restart instead
# of restarting them mid-install (we reboot at the end anyway). Ignored where needrestart isn't installed.
APT="sudo NEEDRESTART_MODE=l DEBIAN_FRONTEND=noninteractive apt-get"

install_system_packages() {
    log "Installing system packages..."
    # Orange Pi 5 Pro (Joshua-Riek Ubuntu 24.04 image): this Bluetooth service never finishes
    # starting (its unit passes "&" to brcm_patchram_plus as a quoted argument), so restarting it
    # hangs apt forever and it holds up every boot. The robot doesn't use Bluetooth.
    if systemctl list-unit-files ap6256s-bluetooth.service > /dev/null 2>&1; then
        echo "Disabling ap6256s-bluetooth.service (hangs on start/restart; not needed)."
        sudo systemctl disable --now ap6256s-bluetooth.service || true
    fi
    $APT update
    $APT upgrade -y
    # Only package names that exist on every OS we support.
    # (libgl1-mesa-glx is gone in Trixie; we don't need it because OpenCV is the headless build.)
    $APT install -y git curl python3-venv v4l-utils network-manager
}

install_pyenv_python() {
    echo "System Python is older than 3.11, so building Python $PYENV_PY_VERSION with pyenv (10-30 min)."
    # Build tools for compiling Python. libncurses-dev is the name that exists on every release.
    $APT install -y build-essential libssl-dev zlib1g-dev libbz2-dev libreadline-dev \
        libsqlite3-dev libffi-dev liblzma-dev tk-dev uuid-dev libncurses-dev xz-utils
    if [ ! -d "$HOME/.pyenv" ]; then
        curl -fsSL https://pyenv.run | bash
    fi
    # Call pyenv by its full path - no need to reload .bashrc.
    # -s = skip if this version is already built (otherwise pyenv stops and asks).
    "$HOME/.pyenv/bin/pyenv" install -s "$PYENV_PY_VERSION"
}

choose_python() {
    log "Choosing a Python for the venv..."
    # RobotPy's 64-bit Pi wheels need Python 3.11 or newer.
    # Bookworm (3.11), Trixie (3.13) and Ubuntu 24.04 (3.12) are fine; Ubuntu 22.04 (3.10) is not.
    SYSTEM_PY_IS_NEW_ENOUGH="$(python3 -c 'import sys; print(sys.version_info >= (3, 11))')"
    if [ "$SYSTEM_PY_IS_NEW_ENOUGH" = "True" ]; then
        PYTHON="python3"
    else
        install_pyenv_python
        PYTHON="$HOME/.pyenv/versions/$PYENV_PY_VERSION/bin/python"
    fi
    echo "Using $($PYTHON --version)"
}

setup_venv() {
    log "Setting up the Python venv at $VENV_DIR..."
    # Reuse an existing venv. Never delete it: the camera service may be using it.
    if [ ! -x "$VENV_DIR/bin/python" ]; then
        "$PYTHON" -m venv "$VENV_DIR"
    fi
    VENV_PY="$VENV_DIR/bin/python"
    "$VENV_PY" -m pip install --upgrade pip
    # Exact versions live in requirements-pi.txt so every board gets the same thing.
    "$VENV_PY" -m pip install -r "$SETUP_DIR/requirements-pi.txt"
    # Import test: find a broken install now, not at the first match.
    "$VENV_PY" -c "import cv2, ntcore, cscore, robotpy_apriltag, wpimath; print('Imports OK. OpenCV', cv2.__version__)"
}

install_reboot_permission() {
    log "Allowing the vision service to reboot the board..."
    # Since the 2026-04-13 Raspberry Pi OS image, sudo asks for a password by default,
    # so the automatic reboot after repeated camera failures would silently fail.
    # This rule allows ONLY reboot without a password.
    RULE="$RUN_USER ALL=(root) NOPASSWD: /usr/sbin/reboot, /sbin/reboot"
    RULE_FILE="/etc/sudoers.d/010-vision-reboot"
    TMP_RULE="$(mktemp)"
    echo "$RULE" > "$TMP_RULE"
    # Check the syntax BEFORE installing - a broken sudoers file can lock you out of sudo.
    sudo visudo -cf "$TMP_RULE"
    sudo install -m 440 -o root -g root "$TMP_RULE" "$RULE_FILE"
    rm -f "$TMP_RULE"
    echo "Installed: $RULE"
}

tune_orange_pi_ubuntu() {
    # Orange Pi on Ubuntu (found on the Joshua-Riek ubuntu-rockchip 24.04 server image, Orange Pi 5 Pro).
    # Every step checks for the specific problem first, so on images without it nothing changes.
    if [[ "$BOARD" != *"Orange Pi"* ]] || [ "${ID:-}" != "ubuntu" ]; then
        return
    fi
    log "Orange Pi + Ubuntu: network handoff and boot speed..."

    # 1. Ubuntu server ships /usr/lib/NetworkManager/conf.d/10-globally-managed-devices.conf, which
    #    leaves every device EXCEPT Wi-Fi unmanaged - the static 'ethernet' profile would never come up.
    #    An empty file with the same name in /etc overrides it.
    if [ -f /usr/lib/NetworkManager/conf.d/10-globally-managed-devices.conf ] \
       && [ ! -f /etc/NetworkManager/conf.d/10-globally-managed-devices.conf ]; then
        sudo touch /etc/NetworkManager/conf.d/10-globally-managed-devices.conf
        echo "NetworkManager now manages ethernet too."
    fi

    # 2. Netplan: hand everything to NetworkManager.
    #    - Wi-Fi files (e.g. a home 60-wifi.yaml used to get online for setup) are kept, renderer switched.
    #    - Files NetworkManager wrote itself (90-NM-*.yaml, e.g. the 'ethernet' profile) or that
    #      already use it (e.g. Orange Pi OS images) are left alone.
    #    - Anything else (cloud-init's DHCP-on-every-port 50-cloud-init.yaml) is renamed *.disabled.
    if [ -d /etc/netplan ]; then
        for f in /etc/netplan/*.yaml; do
            [ -e "$f" ] || continue
            name="$(basename "$f")"
            if [ "$name" = "01-network-manager-all.yaml" ] || [[ "$name" == 90-NM-* ]]; then
                continue
            elif sudo grep -q 'renderer: *NetworkManager' "$f"; then
                continue
            elif sudo grep -q '^\s*wifis:' "$f"; then
                if sudo grep -q 'renderer: *networkd' "$f"; then
                    sudo sed -i 's/renderer: *networkd/renderer: NetworkManager/' "$f"
                    echo "Kept Wi-Fi config $name, now run by NetworkManager."
                fi
            else
                sudo mv "$f" "$f.disabled"
                echo "Disabled $name (renamed to $name.disabled)."
            fi
        done
        printf 'network:\n  version: 2\n  renderer: NetworkManager\n' \
            | sudo tee /etc/netplan/01-network-manager-all.yaml > /dev/null
        sudo chmod 600 /etc/netplan/01-network-manager-all.yaml
    fi

    # 3. Boot speed. With NetworkManager running everything, systemd-networkd manages nothing, so
    #    systemd-networkd-wait-online sat out its full 2-minute timeout on every boot.
    #    NetworkManager-wait-online is off too (~9 s): runCamera waits for its own 10.24.29.x address.
    sudo systemctl disable systemd-networkd.service systemd-networkd.socket 2>/dev/null || true
    sudo systemctl mask systemd-networkd-wait-online.service
    sudo systemctl disable NetworkManager-wait-online.service 2>/dev/null || true

    # 4. cloud-init only matters on the first boot of the image, but it runs on every boot and
    #    waits on the network. (Pi images keep it: set_identity.sh edits their user-data instead.)
    if [ -d /etc/cloud ] && [ ! -f /boot/firmware/user-data ]; then
        sudo touch /etc/cloud/cloud-init.disabled
        echo "cloud-init disabled."
    fi

    # 5. snapd adds seconds to every boot and nothing here uses snaps. Purge it and pin it out.
    if dpkg -s snapd > /dev/null 2>&1; then
        echo "Removing snapd..."
        $APT purge -y snapd
        sudo rm -rf /snap /var/snap /var/lib/snapd /var/cache/snapd "$HOME/snap"
    fi
    printf '# FRC 2429: keep snapd off this board (boot time)\nPackage: snapd\nPin: release a=*\nPin-Priority: -10\n' \
        | sudo tee /etc/apt/preferences.d/no-snapd.pref > /dev/null

    # 6. U-Boot's extlinux menu waits 2 s on every boot. /usr/share/u-boot-menu/conf.d/ubuntu.conf
    #    overrides /etc/default/u-boot, but /etc/u-boot-menu/conf.d/ is read after it.
    if command -v u-boot-update > /dev/null; then
        sudo mkdir -p /etc/u-boot-menu/conf.d
        printf 'U_BOOT_PROMPT="0"\nU_BOOT_TIMEOUT="1"\n' | sudo tee /etc/u-boot-menu/conf.d/99-frc2429.conf > /dev/null
        sudo u-boot-update > /dev/null
        echo "U-Boot boot menu delay removed."
    fi
}

setup_ethernet() {
    log "Setting up the static 'ethernet' profile..."
    # Use the first wired interface: eth0 on a Pi, enP3p49s0 or enP4p65s0 on an Orange Pi 5 Plus,
    # enP4p65s0 on an Orange Pi 5 Pro (Ubuntu 24.04, yt6801 driver).
    # To choose a different port:  ETH_IF=enP4p65s0 bash setup_files/setup.sh
    WIRED_DEVICES="$(nmcli -t -f DEVICE,TYPE device | grep ':ethernet$' || true)"
    FIRST_WIRED="$(echo "$WIRED_DEVICES" | head -n 1 | cut -d: -f1)"
    ETH_IF="${ETH_IF:-$FIRST_WIRED}"
    if [ -z "$ETH_IF" ]; then
        echo "ERROR: no wired interface found. Run 'nmcli device' to list them."
        exit 1
    fi
    echo "Wired interface: $ETH_IF"

    if nmcli connection show ethernet > /dev/null 2>&1; then
        # Keep the existing IP; set_identity.sh is the tool for changing it.
        echo "Profile 'ethernet' already exists - keeping its IP."
        sudo nmcli connection modify ethernet connection.interface-name "$ETH_IF"
    else
        sudo nmcli connection add type ethernet con-name ethernet ifname "$ETH_IF" \
            ipv4.method manual ipv4.addresses "$DEFAULT_IP/24" ipv4.gateway 10.24.29.1 \
            ipv4.dns "8.8.8.8 8.8.4.4"
    fi
    # Priority 100 beats any automatic DHCP profile, so the static IP always wins at boot.
    sudo nmcli connection modify ethernet connection.autoconnect yes connection.autoconnect-priority 100

    # The old setup_pi.sh saved a DHCP profile for the same port. Turn off its autoconnect
    # (we don't delete it: that would drop your SSH session if you're using it right now).
    if nmcli connection show "Wired connection 1" > /dev/null 2>&1; then
        sudo nmcli connection modify "Wired connection 1" connection.autoconnect no
        echo "Disabled autoconnect on 'Wired connection 1'."
    fi
    # Not activated now (that could drop your SSH session); it takes effect on reboot.
}

setup_shop_wifi() {
    log "Shop Wi-Fi (FRC-2429)..."
    if nmcli connection show FRC-2429 > /dev/null 2>&1; then
        echo "Already set up."
        return
    fi
    # The password is typed here and never stored in git.
    read -rsp "FRC-2429 Wi-Fi password (press Enter to skip): " WIFI_PASSWORD
    echo
    if [ -z "$WIFI_PASSWORD" ]; then
        echo "Skipped."
        return
    fi
    sudo nmcli connection add type wifi con-name FRC-2429 ssid FRC-2429 \
        wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$WIFI_PASSWORD"
}

setup_bashrc() {
    log "Adding the vision shortcuts to ~/.bashrc..."
    # We add ONE line that loads bashrc_additions from the repo, so a git pull updates the aliases.
    SOURCE_LINE=". \"$SETUP_DIR/bashrc_additions\"   # FRC 2429 vision shortcuts"
    if grep -qF "$SETUP_DIR/bashrc_additions" "$HOME/.bashrc"; then
        echo "Already there."
    else
        echo "" >> "$HOME/.bashrc"
        echo "$SOURCE_LINE" >> "$HOME/.bashrc"
        echo "Added: $SOURCE_LINE"
    fi
}

install_service() {
    log "Installing runCamera.service..."
    TEMPLATE="$SETUP_DIR/runCamera.service.template"
    UNIT_FILE="/etc/systemd/system/runCamera.service"
    # Fill in this board's user and repo path.
    sed -e "s|@USER@|$RUN_USER|g" -e "s|@REPO@|$REPO_DIR|g" "$TEMPLATE" | sudo tee "$UNIT_FILE" > /dev/null
    sudo systemctl daemon-reload
    # Enable only. It starts on the next boot, after set_identity.sh has named the board.
    sudo systemctl enable runCamera.service
}

# --- Main ---
detect_system
check_internet
install_system_packages
choose_python
setup_venv
install_reboot_permission
tune_orange_pi_ubuntu
setup_ethernet
setup_shop_wifi
setup_bashrc
install_service

log "Setup complete!"
echo "Next:  sudo bash $SETUP_DIR/set_identity.sh <hostname> <ip>"
echo "Then:  sudo reboot"
