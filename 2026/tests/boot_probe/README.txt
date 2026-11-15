Boot probe - why does the network only come up every other boot?
=================================================================
Orange Pi images keep /var/log in RAM, so a power pull erases the logs of the bad boot.
This probe writes one line per boot to ~/bootprobe/boots.log on the NVMe and syncs it.

Install (on the Orange Pi, from the repo):   sudo bash tests/boot_probe/install.sh
Read results:                                 cat ~/bootprobe/boots.log
Failed boots also get a detail file:          ~/bootprobe/boot-<N>-FAIL-....txt
                                             (read these after the next GOOD boot)

Example line:
#7  FAIL-no-link  prev=POWER-PULL  pcie=up nic=present carrier=0 speed=? ip=none ping=FAIL link_at_s=none fs_recovery=1

EXPERIMENT - do each phase, 10 boots each. Keep the cable/radio port the same throughout.
Before starting: is the roboRIO on? (The probe pings 10.24.29.2. On a bench, edit PING_TARGET.)

  A. Clean reboots (unattended):   echo 10 > ~/bootprobe/auto_reboots_left ; sudo reboot
  B. Power pull, SHORT off (~2 s):  pull power, count 2, plug back in, wait 1 min, repeat
  C. Power pull, LONG off (~30 s):  pull power, wait 30 s, plug back in, wait 1 min, repeat
  D. Clean poweroff, then pull:     sudo poweroff, wait for the LED to stop, pull/replug, wait 1 min
     (Reconnect over SSH between boots only on a good boot; on a bad one just do the next cycle.)

READING THE RESULTS
  Fails in B/C but not D        -> the damage is from the unclean shutdown (software/filesystem
                                   state), not the cold start. Look at fs_recovery.
  Fails in B/C/D but not A      -> cold power-up problem (hardware power sequencing / power supply).
  B much worse than C           -> power not fully draining in 2 s (brown-out). Longer off-time or
                                   a better supply fixes it; a software retry can mask it.
  Fails alternate even in A     -> not power at all. Check prev=clean(vision_reboot=yes): the
                                   vision code rebooting the board after camera failures.

  Which layer failed:
  FAIL-pcie-or-nic -> the RTL8125 didn't show up on PCIe. Fix direction: PCIe rescan/retry at boot.
  FAIL-no-link   -> chip is there, no Ethernet link. Fix direction: radio port/cable, or reset the
                    PHY (driver reload) at boot.
  FAIL-no-ip     -> link is up but NetworkManager didn't apply the profile. Check its log section.
  FAIL-ping      -> IP is fine; the problem is on the other end (radio/roboRIO).

Also record what powers the board in each phase (wall USB-C adapter vs robot buck converter):
USB-C power that negotiates badly is a classic cause of every-other-boot failures.
