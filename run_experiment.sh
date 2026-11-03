#!/usr/bin/env bash
# Loads the rt_imu driver against the i2c-stub virtual I2C chip, then measures
# the driver thread's wake-up latency idle and under CPU load.
# Usage: sudo ./run_experiment.sh [seconds_per_phase]   (default 60)
set -euo pipefail
SECS=${1:-60}
[ "$(id -u)" -eq 0 ] || { echo "run with sudo"; exit 1; }

echo "== Kernel: $(uname -r)  ($(uname -v | grep -o 'PREEMPT_RT' || echo 'not PREEMPT_RT'))"

# 1) Virtual I2C adapter with a fake chip at address 0x68 (MPU-6050 default)
modprobe i2c-dev
modprobe i2c-stub chip_addr=0x68
BUS=$(i2cdetect -l | grep -i "smbus stub" | head -1 | cut -f1 | cut -d- -f2)
echo "== i2c-stub is bus $BUS"

# 2) Program the fake chip's registers like a real MPU-6050
i2cset -y "$BUS" 0x68 0x75 0x68          # WHO_AM_I = 0x68
i2cset -y "$BUS" 0x68 0x3F 0x40          # ACCEL_ZOUT_H \  0x4000 = 16384 = 1 g
i2cset -y "$BUS" 0x68 0x40 0x00          # ACCEL_ZOUT_L /
i2cset -y "$BUS" 0x68 0x47 0x00          # GYRO_ZOUT_H  \  0x0041 = 65 ~ 0.5 deg/s
i2cset -y "$BUS" 0x68 0x48 0x41          # GYRO_ZOUT_L  /

# 3) Load the driver and create the device (this calls probe())
insmod ./rt_imu.ko
echo rt_imu 0x68 > "/sys/bus/i2c/devices/i2c-$BUS/new_device"
DEV="/sys/bus/i2c/devices/$BUS-0068"
sleep 1
dmesg | grep rt_imu | tail -2
echo "== sample: $(cat $DEV/sample)"

cleanup() {
  echo 0x68 > "/sys/bus/i2c/devices/i2c-$BUS/delete_device" 2>/dev/null || true
  rmmod rt_imu 2>/dev/null || true
  rmmod i2c-stub 2>/dev/null || true
}
trap cleanup EXIT

# 4) Idle measurement
echo 1 > "$DEV/reset_stats"; sleep "$SECS"
echo "== IDLE      $(cat $DEV/latency)"

# 5) Under load: all CPUs busy plus I/O and memory pressure
echo 1 > "$DEV/reset_stats"
stress-ng --cpu "$(nproc)" --io 2 --vm 1 --vm-bytes 256M --timeout "${SECS}s" >/dev/null 2>&1 &
sleep "$SECS"; wait || true
echo "== UNDER LOAD $(cat $DEV/latency)"
