// SPDX-License-Identifier: GPL-2.0
/*
 * rt_imu - I2C driver for an MPU-6050-compatible IMU with a 100 Hz
 *          real-time sampling thread that measures its own wake-up latency.
 *
 * Hardware note: written against the MPU-6050 register map. It was tested
 * with the Linux "i2c-stub" virtual SMBus adapter (no physical sensor),
 * which emulates a chip whose registers can be set with i2cset.
 *
 * What it does:
 *   probe():  checks WHO_AM_I (0x75 == 0x68), wakes the chip (PWR_MGMT_1 = 0),
 *             starts a kernel thread with SCHED_FIFO priority.
 *   thread:   wakes on absolute 10 ms deadlines (hrtimer-based sleep),
 *             reads 14 bytes (accel, temp, gyro) in one I2C block read,
 *             stores the latest sample, records wake-up lateness.
 *   sysfs:    /sys/bus/i2c/devices/<bus>-0068/{sample,latency,reset_stats}
 */

#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/sysfs.h>
#include <linux/version.h>

#define REG_ACCEL_XOUT_H 0x3B   /* 14 bytes: AX AY AZ TEMP GX GY GZ (big-endian) */
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75
#define WHO_AM_I_VALUE   0x68
#define SAMPLE_BYTES     14

static unsigned int period_us = 10000;          /* 100 Hz */
module_param(period_us, uint, 0444);
MODULE_PARM_DESC(period_us, "Sampling period in microseconds (default 10000 = 100 Hz)");

/* Histogram of wake-up lateness: bucket i counts latencies in [i, i+1) * 10 us,
 * last bucket collects everything >= 990 us. */
#define HIST_BUCKETS 100
#define HIST_STEP_NS 10000

struct rt_imu {
	struct i2c_client *client;
	struct task_struct *thread;
	struct mutex lock;               /* protects everything below */
	s16 accel[3], gyro[3], temp;
	u64 samples, read_errors;
	s64 lat_min_ns, lat_max_ns, lat_sum_ns;
	u32 hist[HIST_BUCKETS];
};

static int rt_imu_read_sample(struct rt_imu *imu)
{
	u8 buf[SAMPLE_BYTES];
	int ret, i;

	/* One block read keeps the 14 bytes consistent with each other. */
	ret = i2c_smbus_read_i2c_block_data(imu->client, REG_ACCEL_XOUT_H,
					    SAMPLE_BYTES, buf);
	if (ret != SAMPLE_BYTES)
		return ret < 0 ? ret : -EIO;

	mutex_lock(&imu->lock);
	for (i = 0; i < 3; i++) {
		imu->accel[i] = (s16)((buf[2 * i] << 8) | buf[2 * i + 1]);
		imu->gyro[i] = (s16)((buf[8 + 2 * i] << 8) | buf[8 + 2 * i + 1]);
	}
	imu->temp = (s16)((buf[6] << 8) | buf[7]);
	mutex_unlock(&imu->lock);
	return 0;
}

static void rt_imu_record_latency(struct rt_imu *imu, s64 lat_ns)
{
	int bucket = lat_ns < 0 ? 0 : (int)div_s64(lat_ns, HIST_STEP_NS);

	if (bucket >= HIST_BUCKETS)
		bucket = HIST_BUCKETS - 1;
	mutex_lock(&imu->lock);
	if (imu->samples == 0 || lat_ns < imu->lat_min_ns)
		imu->lat_min_ns = lat_ns;
	if (imu->samples == 0 || lat_ns > imu->lat_max_ns)
		imu->lat_max_ns = lat_ns;
	imu->lat_sum_ns += lat_ns;
	imu->hist[bucket]++;
	imu->samples++;
	mutex_unlock(&imu->lock);
}

static int rt_imu_thread(void *data)
{
	struct rt_imu *imu = data;
	ktime_t next = ktime_add_us(ktime_get(), period_us);

	/* Real-time priority for this kernel thread (SCHED_FIFO, mid priority). */
	sched_set_fifo(current);

	while (!kthread_should_stop()) {
		/* Sleep until an ABSOLUTE deadline: no drift between cycles. */
		set_current_state(TASK_UNINTERRUPTIBLE);
		schedule_hrtimeout(&next, HRTIMER_MODE_ABS);

		rt_imu_record_latency(imu, ktime_to_ns(ktime_sub(ktime_get(), next)));
		if (rt_imu_read_sample(imu)) {
			mutex_lock(&imu->lock);
			imu->read_errors++;
			mutex_unlock(&imu->lock);
		}
		next = ktime_add_us(next, period_us);
	}
	return 0;
}

/* ---- sysfs ------------------------------------------------------------- */

static ssize_t sample_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rt_imu *imu = i2c_get_clientdata(to_i2c_client(dev));
	ssize_t n;

	mutex_lock(&imu->lock);
	/* Raw values. At default ranges: accel 16384 LSB/g, gyro 131 LSB/(deg/s). */
	n = sysfs_emit(buf, "accel %d %d %d gyro %d %d %d temp %d\n",
		       imu->accel[0], imu->accel[1], imu->accel[2],
		       imu->gyro[0], imu->gyro[1], imu->gyro[2], imu->temp);
	mutex_unlock(&imu->lock);
	return n;
}
static DEVICE_ATTR_RO(sample);

static ssize_t latency_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rt_imu *imu = i2c_get_clientdata(to_i2c_client(dev));
	u64 count, p99_target, seen = 0;
	int i, p50 = -1, p99 = -1;
	ssize_t n;

	mutex_lock(&imu->lock);
	count = imu->samples;
	if (count == 0) {
		mutex_unlock(&imu->lock);
		return sysfs_emit(buf, "no samples yet\n");
	}
	p99_target = div_u64(count * 99 + 99, 100);
	for (i = 0; i < HIST_BUCKETS; i++) {
		seen += imu->hist[i];
		if (p50 < 0 && seen * 2 >= count)
			p50 = i;
		if (p99 < 0 && seen >= p99_target)
			p99 = i;
	}
	n = sysfs_emit(buf,
		"samples %llu errors %llu min_us %lld avg_us %lld p50_us <%d p99_us <%d max_us %lld\n",
		count, imu->read_errors,
		div_s64(imu->lat_min_ns, 1000),
		div_s64(div64_s64(imu->lat_sum_ns, (s64)count), 1000),
		(p50 + 1) * HIST_STEP_NS / 1000, (p99 + 1) * HIST_STEP_NS / 1000,
		div_s64(imu->lat_max_ns, 1000));
	mutex_unlock(&imu->lock);
	return n;
}
static DEVICE_ATTR_RO(latency);

static ssize_t reset_stats_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t len)
{
	struct rt_imu *imu = i2c_get_clientdata(to_i2c_client(dev));

	mutex_lock(&imu->lock);
	imu->samples = 0;
	imu->read_errors = 0;
	imu->lat_sum_ns = 0;
	memset(imu->hist, 0, sizeof(imu->hist));
	mutex_unlock(&imu->lock);
	return len;
}
static DEVICE_ATTR_WO(reset_stats);

static struct attribute *rt_imu_attrs[] = {
	&dev_attr_sample.attr,
	&dev_attr_latency.attr,
	&dev_attr_reset_stats.attr,
	NULL,
};
ATTRIBUTE_GROUPS(rt_imu);

/* ---- probe / remove ---------------------------------------------------- */

static int rt_imu_probe(struct i2c_client *client)
{
	struct rt_imu *imu;
	int who, ret;

	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_SMBUS_BYTE_DATA | I2C_FUNC_SMBUS_READ_I2C_BLOCK))
		return -EOPNOTSUPP;

	who = i2c_smbus_read_byte_data(client, REG_WHO_AM_I);
	if (who < 0)
		return who;
	if (who != WHO_AM_I_VALUE) {
		dev_err(&client->dev, "unexpected WHO_AM_I 0x%02x (expected 0x%02x)\n",
			who, WHO_AM_I_VALUE);
		return -ENODEV;
	}

	/* Wake up: clear the SLEEP bit in PWR_MGMT_1. */
	ret = i2c_smbus_write_byte_data(client, REG_PWR_MGMT_1, 0x00);
	if (ret)
		return ret;

	imu = devm_kzalloc(&client->dev, sizeof(*imu), GFP_KERNEL);
	if (!imu)
		return -ENOMEM;
	imu->client = client;
	mutex_init(&imu->lock);
	i2c_set_clientdata(client, imu);

	imu->thread = kthread_run(rt_imu_thread, imu, "rt_imu/%d-%02x",
				  client->adapter->nr, client->addr);
	if (IS_ERR(imu->thread))
		return PTR_ERR(imu->thread);

	dev_info(&client->dev, "rt_imu ready, sampling every %u us\n", period_us);
	return 0;
}

/* remove() returns void since Linux 6.1 (int before). */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 1, 0)
static void rt_imu_remove(struct i2c_client *client)
#else
static int rt_imu_remove(struct i2c_client *client)
#endif
{
	struct rt_imu *imu = i2c_get_clientdata(client);

	kthread_stop(imu->thread);
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 1, 0)
	return 0;
#endif
}

static const struct i2c_device_id rt_imu_id[] = {
	{ "rt_imu", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, rt_imu_id);

static struct i2c_driver rt_imu_driver = {
	.driver = {
		.name = "rt_imu",
		.dev_groups = rt_imu_groups,
	},
	/* Single-argument probe is .probe since 6.3, .probe_new before. */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 3, 0)
	.probe = rt_imu_probe,
#else
	.probe_new = rt_imu_probe,
#endif
	.remove = rt_imu_remove,
	.id_table = rt_imu_id,
};
module_i2c_driver(rt_imu_driver);

MODULE_AUTHOR("Pratiksha Pendse");
MODULE_DESCRIPTION("MPU-6050-compatible I2C IMU driver with real-time sampling thread");
MODULE_LICENSE("GPL");
