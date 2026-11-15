"""
Decides whether the vision code may reboot the board, and does the reboot.

Rules:
  - Never reboot while the robot is enabled or connected to the field (FMS).
    Losing one camera is better than losing all vision for 40+ seconds mid-match.
  - At most ONE automatic reboot until the cameras have run healthily again.
    This stops a broken or unplugged camera from causing an endless reboot loop.
    The marker file is on disk (not /tmp, which is wiped at boot) so it survives the reboot.
"""
import logging
import os
import subprocess
from pathlib import Path

log = logging.getLogger("reboot_guard")

# Exists = "we already rebooted once and the cameras haven't been healthy since".
MARKER_FILE = Path.home() / ".vision_auto_reboot_used"

# Bits of /FMSInfo/FMSControlData, published by the Driver Station through the roboRIO.
ENABLED_BIT = 0x01
FMS_ATTACHED_BIT = 0x10


class RebootGuard:
    def __init__(self, ntinst):
        self.ntinst = ntinst
        self.fms_entry = ntinst.getEntry("/FMSInfo/FMSControlData")

    def _robot_is_busy(self):
        """True if the robot is enabled or on the field.
        Unknown (no NetworkTables connection or no data yet) counts as not busy,
        so recovery still works on the bench."""
        try:
            if not self.ntinst.isConnected():
                return False
            raw_value = self.fms_entry.getValue().value()   # None until the roboRIO publishes it
        except Exception as e:
            # Never let this check crash the supervisor; treat it as "unknown".
            log.warning(f"Could not read robot state from NetworkTables: {e}")
            return False
        if not isinstance(raw_value, (int, float)):
            return False
        control_word = int(raw_value)
        enabled = bool(control_word & ENABLED_BIT)
        on_field = bool(control_word & FMS_ATTACHED_BIT)
        return enabled or on_field

    def reboot_if_allowed(self, reason):
        """Reboot the board unless a rule says no. Returns True if the reboot was started."""
        log.error(f"Reboot requested: {reason}")

        if self._robot_is_busy():
            log.error("NOT rebooting: robot is enabled or on the field. Continuing without this camera.")
            return False

        if MARKER_FILE.exists():
            log.error(f"NOT rebooting: already rebooted once and the cameras never recovered. "
                      f"Delete {MARKER_FILE} to allow it again.")
            return False

        # Write the marker first, and force it to disk: this filesystem can delay writes by minutes.
        with open(MARKER_FILE, "w") as f:
            f.write(reason + "\n")
            f.flush()
            os.fsync(f.fileno())

        log.error("VISION AUTO-REBOOT: rebooting the board now")   # tests/boot_probe greps for this
        # -n: fail at once instead of waiting for a password (setup.sh installs the sudo rule).
        result = subprocess.run(["sudo", "-n", "reboot"], capture_output=True, text=True)
        if result.returncode != 0:
            log.error(f"reboot FAILED (rc={result.returncode}): {result.stderr.strip()} — run setup_files/setup.sh")
            MARKER_FILE.unlink(missing_ok=True)   # no reboot happened, so it wasn't "used"
            return False
        return True

    def mark_healthy(self):
        """Call once the cameras have run healthily for a while: allows a future reboot again."""
        if MARKER_FILE.exists():
            MARKER_FILE.unlink()
            log.info("Cameras healthy after the automatic reboot - automatic reboot allowed again.")
