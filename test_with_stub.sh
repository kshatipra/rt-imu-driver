#!/usr/bin/env bash
# Tests the driver with the simulated I2C chip from i2c-stub.
# Usage: sudo ./test_with_stub.sh
set -euo pipefail

fail() { echo "FAILED: $1"; exit 1; }

modprobe i2c-dev
modprobe i2c-stub chip_addr=0x68
BUS=$(i2cdetect -l | grep -i "smbus stub" | head -1 | cut -f1 | cut -d- -f2)
ADAPTER="/sys/bus/i2c/devices/i2c-$BUS"
DEVICE="/sys/bus/i2c/devices/$BUS-0068"

cleanup() {
  [ -e "$DEVICE" ] && echo 0x68 > "$ADAPTER/delete_device"
  rmmod rt_imu 2>/dev/null || true
  rmmod i2c-stub 2>/dev/null || true
}
trap cleanup EXIT

insmod ./rt_imu.ko

echo "A chip with the wrong ID is refused"
echo rt_imu 0x68 > "$ADAPTER/new_device"
[ ! -e "$DEVICE/sample" ] || fail "driver started with a wrong chip"
echo 0x68 > "$ADAPTER/delete_device"

echo "The right chip is read correctly"
i2cset -y "$BUS" 0x68 0x75 0x68   # ID
i2cset -y "$BUS" 0x68 0x6B 0x40   # asleep, like after power-on
i2cset -y "$BUS" 0x68 0x3F 0xC0   # acceleration z = 0xC000 = -16384
i2cset -y "$BUS" 0x68 0x48 0x41   # rotation z = 0x0041 = 65
echo rt_imu 0x68 > "$ADAPTER/new_device"
sleep 2
SAMPLE=$(cat "$DEVICE/sample")
[ "$SAMPLE" = "accel 0 0 -16384 gyro 0 0 65 temp 0" ] || fail "got: $SAMPLE"

echo "It reads about 100 times per second, without errors"
echo 1 > "$DEVICE/reset_stats"
sleep 5
LATENCY=$(cat "$DEVICE/latency")
echo "  $LATENCY"
read -r _ COUNT _ ERRORS _ <<< "$LATENCY"
[ "$ERRORS" -eq 0 ] || fail "read errors"
[ "$COUNT" -ge 450 ] && [ "$COUNT" -le 550 ] || fail "$COUNT samples in 5 seconds"

echo "It can be removed, and the chip was woken up"
echo 0x68 > "$ADAPTER/delete_device"
[ "$(i2cget -y "$BUS" 0x68 0x6B)" = "0x00" ] || fail "chip still asleep"
rmmod rt_imu

echo "All tests passed"
