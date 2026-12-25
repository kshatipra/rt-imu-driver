# IMU driver for Linux

A Linux kernel driver in C for a motion sensor (MPU-6050) on the I²C bus. It reads the sensor 100 times per second and measures how late each reading starts.

**It has only been tested with a simulated sensor**, not with a real one and not on a Raspberry Pi. Linux has a module for this, `i2c-stub`: it creates a fake I²C chip whose registers you can fill yourself.

## How it works

1. When the driver is loaded for a device, it reads the chip's ID. With a wrong ID it refuses to start.
2. It wakes the sensor up and starts a kernel thread with real-time priority (`SCHED_FIFO`).
3. The thread sleeps until a fixed time, reads all 14 bytes in one go and saves them. The next time is always exactly 10 ms later, so delays don't add up.
4. Each time, it notes how late it woke up.

The results can be read like files:

```
$ cat /sys/bus/i2c/devices/0-0068/sample
accel 0 0 16384 gyro 0 0 65 temp 0
```

`latency` shows the lowest, average and highest delay. Writing to `reset_stats` starts the measurement again. The values in `sample` are raw: 16384 means 1 g.

## Try it

Use a virtual machine. A mistake in a kernel module can crash the whole system.

```
sudo apt install build-essential linux-headers-$(uname -r) linux-modules-extra-$(uname -r) i2c-tools stress-ng
make
sudo ./test_with_stub.sh
```

The test checks that a wrong chip is refused, that the values are right and that the driver can be removed again. With Secure Boot on, Linux refuses to load the module.

## Still open: normal and real-time kernel

`sudo ./run_experiment.sh 60` measures the delay for 60 seconds idle and 60 seconds with the processor fully loaded. The plan is to run it on a normal kernel and on one with `PREEMPT_RT`, and to compare the highest delays. I don't have results for this yet.
