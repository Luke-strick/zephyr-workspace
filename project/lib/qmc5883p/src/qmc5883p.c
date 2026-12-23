/*
 * QST QMC5883P 3-axis magnetometer, polled
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT qst_qmc5883p

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(qmc5883p, CONFIG_SENSOR_LOG_LEVEL);

#define REG_CHIP_ID   0x00
#define REG_DATA      0x01
#define REG_CTRL1     0x0A
#define REG_CTRL2     0x0B
#define REG_AXIS_SIGN 0x29

#define CHIP_ID 0x80

#define CTRL1_MODE_NORMAL FIELD_PREP(GENMASK(1, 0), 1)
#define CTRL1_ODR_200HZ   FIELD_PREP(GENMASK(3, 2), 3)
#define CTRL1_OSR1_8      FIELD_PREP(GENMASK(5, 4), 0)
#define CTRL1_OSR2_8      FIELD_PREP(GENMASK(7, 6), 3)

#define CTRL2_SET_RESET_ON FIELD_PREP(GENMASK(1, 0), 0)
#define CTRL2_RANGE_8G     FIELD_PREP(GENMASK(3, 2), 2)
#define CTRL2_SOFT_RESET   BIT(7)

/* Axis sign definition from the datasheet setup examples */
#define AXIS_SIGN 0x06

#define LSB_PER_GAUSS  3750
#define RESET_DELAY_MS 50

struct qmc5883p_data {
	int16_t raw[3];
};

static int qmc5883p_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	const struct i2c_dt_spec *i2c = dev->config;
	struct qmc5883p_data *data = dev->data;
	uint8_t buf[6];
	int ret;

	if (chan != SENSOR_CHAN_ALL && chan != SENSOR_CHAN_MAGN_XYZ &&
	    chan != SENSOR_CHAN_MAGN_X && chan != SENSOR_CHAN_MAGN_Y &&
	    chan != SENSOR_CHAN_MAGN_Z) {
		return -ENOTSUP;
	}

	ret = i2c_burst_read_dt(i2c, REG_DATA, buf, sizeof(buf));
	if (ret < 0) {
		return ret;
	}

	for (int i = 0; i < 3; i++) {
		data->raw[i] = (int16_t)sys_get_le16(&buf[2 * i]);
	}

	return 0;
}

static void qmc5883p_convert(struct sensor_value *val, int16_t raw)
{
	(void)sensor_value_from_micro(val, (int64_t)raw * 1000000 / LSB_PER_GAUSS);
}

static int qmc5883p_channel_get(const struct device *dev, enum sensor_channel chan,
				struct sensor_value *val)
{
	const struct qmc5883p_data *data = dev->data;

	switch (chan) {
	case SENSOR_CHAN_MAGN_X:
		qmc5883p_convert(val, data->raw[0]);
		break;
	case SENSOR_CHAN_MAGN_Y:
		qmc5883p_convert(val, data->raw[1]);
		break;
	case SENSOR_CHAN_MAGN_Z:
		qmc5883p_convert(val, data->raw[2]);
		break;
	case SENSOR_CHAN_MAGN_XYZ:
		for (int i = 0; i < 3; i++) {
			qmc5883p_convert(&val[i], data->raw[i]);
		}
		break;
	default:
		return -ENOTSUP;
	}

	return 0;
}

static int qmc5883p_init(const struct device *dev)
{
	const struct i2c_dt_spec *i2c = dev->config;
	uint8_t id;
	int ret;

	if (!i2c_is_ready_dt(i2c)) {
		return -ENODEV;
	}

	ret = i2c_reg_read_byte_dt(i2c, REG_CHIP_ID, &id);
	if (ret < 0) {
		return ret;
	}
	if (id != CHIP_ID) {
		LOG_ERR("Unexpected chip ID 0x%02x", id);
		return -ENODEV;
	}

	ret = i2c_reg_write_byte_dt(i2c, REG_CTRL2, CTRL2_SOFT_RESET);
	if (ret < 0) {
		return ret;
	}
	k_msleep(RESET_DELAY_MS);

	ret = i2c_reg_write_byte_dt(i2c, REG_AXIS_SIGN, AXIS_SIGN);
	if (ret < 0) {
		return ret;
	}

	ret = i2c_reg_write_byte_dt(i2c, REG_CTRL2, CTRL2_RANGE_8G | CTRL2_SET_RESET_ON);
	if (ret < 0) {
		return ret;
	}

	return i2c_reg_write_byte_dt(i2c, REG_CTRL1, CTRL1_OSR2_8 | CTRL1_OSR1_8 |
				     CTRL1_ODR_200HZ | CTRL1_MODE_NORMAL);
}

static DEVICE_API(sensor, qmc5883p_api) = {
	.sample_fetch = qmc5883p_sample_fetch,
	.channel_get = qmc5883p_channel_get,
};

#define QMC5883P_DEFINE(inst)                                                     \
	static struct qmc5883p_data qmc5883p_data_##inst;                         \
	static const struct i2c_dt_spec qmc5883p_i2c_##inst =                     \
		I2C_DT_SPEC_INST_GET(inst);                                       \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, qmc5883p_init, NULL,                   \
				     &qmc5883p_data_##inst, &qmc5883p_i2c_##inst, \
				     POST_KERNEL, CONFIG_SENSOR_INIT_PRIORITY,    \
				     &qmc5883p_api);

DT_INST_FOREACH_STATUS_OKAY(QMC5883P_DEFINE)
