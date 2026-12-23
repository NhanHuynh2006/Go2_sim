#!/bin/bash
# Run the Go2's Orin at its highest performance, every boot.
#
# The Orin Nano 8GB (p3767-0003) on JetPack 5.1.1 has two power modes, 15W (0)
# and 7W (1); 15W is the top one. It already allows the hardware's maximum
# frequencies (CPU 1.51 GHz, GPU 625 MHz) but lets DVFS drop them when idle, and
# the ramp back up adds latency exactly when a scan or an MPPI cycle arrives.
# jetson_clocks pins every CPU core and the GPU at their maximum and the fan at
# full speed. Measured before: tj 66 C with the navigation stack running.
set -u
log() { logger -t go2-max-performance "$*"; echo "$*"; }

/usr/sbin/nvpmodel -m 0 >/dev/null 2>&1 || /usr/bin/nvpmodel -m 0 >/dev/null 2>&1
mode=$( (/usr/sbin/nvpmodel -q 2>/dev/null || /usr/bin/nvpmodel -q 2>/dev/null) | head -1)
log "power mode: ${mode}"

/usr/bin/jetson_clocks
for c in /sys/devices/system/cpu/cpu[0-9]*/cpufreq; do
    log "$(basename "$(dirname "$c")"): min $(cat "$c/scaling_min_freq") max $(cat "$c/scaling_max_freq") kHz"
done
log "gpu: min $(cat /sys/devices/17000000.ga10b/devfreq_dev/min_freq 2>/dev/null) max $(cat /sys/devices/17000000.ga10b/devfreq_dev/max_freq 2>/dev/null) Hz"
