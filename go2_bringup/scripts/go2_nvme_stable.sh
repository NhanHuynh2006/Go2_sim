#!/bin/bash
# Keep the Go2's Orin NVMe out of PCIe/NVMe low-power states. Installed as a
# systemd oneshot (go2-nvme-stable.service) that runs early at every boot.
#
# Why: on 2026-09-13 the Orin froze four times. The kernel log of the one we
# caught says exactly what happened:
#
#   nvme nvme0: frozen state error detected, reset controller
#   pcieport 0004:00:00.0: AER: Uncorrected (Non-Fatal) ... Surprise Down Error
#   INFO: task jbd2/nvme0n1p1-:207 blocked for more than 241 seconds  (blk_queue_enter)
#
# The PCIe link to the system SSD dropped, the controller reset never finished,
# the block queue stayed frozen, and every process that touched the disk --
# sshd included -- blocked, while the kernel's network stack still answered
# ping. It happened with ASPM on its most aggressive policy (powersupersave)
# and NVMe autonomous power-state transitions allowed (100 ms), and each time
# right after a sensor was plugged in or started drawing current. NVIDIA's
# forum carries the same "frozen state error detected" report on Orin NX, and
# the common mitigation -- also what the kernel itself suggests -- is
# pcie_aspm=off with nvme_core.default_ps_max_latency_us=0. This applies the
# runtime equivalent without touching the bootloader.
#
# Revert: sudo systemctl disable --now go2-nvme-stable.service ; reboot
set -u
log() { echo "go2-nvme-stable: $*"; }

if [ -w /sys/module/pcie_aspm/parameters/policy ]; then
    echo performance > /sys/module/pcie_aspm/parameters/policy \
        && log "ASPM policy -> $(cat /sys/module/pcie_aspm/parameters/policy)"
fi

for dev in /sys/class/nvme/nvme*; do
    [ -d "$dev" ] || continue
    tol="$dev/power/pm_qos_latency_tolerance_us"
    if [ -w "$tol" ]; then
        # 0 = no exit latency tolerated = APST effectively off: the drive stays in PS0.
        echo 0 > "$tol" && log "$(basename "$dev") APST latency tolerance -> $(cat "$tol")"
    fi
done

# Newly probed controllers (after a reset) inherit this default.
if [ -w /sys/module/nvme_core/parameters/default_ps_max_latency_us ]; then
    echo 0 > /sys/module/nvme_core/parameters/default_ps_max_latency_us \
        && log "nvme_core default_ps_max_latency_us -> 0"
fi

# Link power management for the PCIe root ports and the NVMe itself.
for d in /sys/bus/pci/devices/*; do
    cls=$(cat "$d/class" 2>/dev/null)
    case "$cls" in
        0x010802|0x060400) [ -w "$d/power/control" ] && echo on > "$d/power/control" ;;
    esac
done
log "PCIe runtime PM forced on for NVMe and root ports"
exit 0
