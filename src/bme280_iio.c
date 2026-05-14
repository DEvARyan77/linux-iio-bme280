// SPDX-License-Identifier: GPL-2.0-only
/*
 * bme280_iio.c - Bosch BME280 temperature/pressure/humidity IIO driver
 *
 * Registers with the Linux Industrial I/O (IIO) subsystem, exposing
 * sensor channels via sysfs and triggered buffering via /dev/iio:deviceN.
 *
 * Wiring (Raspberry Pi 4):
 *   BME280 VCC  -> 3.3V (Pin 1)
 *   BME280 GND  -> GND  (Pin 6)
 *   BME280 SDA  -> GPIO2/SDA1 (Pin 3)
 *   BME280 SCL  -> GPIO3/SCL1 (Pin 5)
 *
 * Author: Dev Aryan <devaryan7766@gmail.com>
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/buffer.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>
#include <linux/regmap.h>
#include <linux/delay.h>
#include <linux/bitfield.h>

#include "bme280_iio.h"

/* ─── Register map ─────────────────────────────────────────────────── */
#define BME280_REG_CHIP_ID        0xD0
#define BME280_CHIP_ID            0x60
#define BME280_REG_RESET          0xE0
#define BME280_RESET_WORD         0xB6
#define BME280_REG_STATUS         0xF3
#define BME280_REG_CTRL_HUM       0xF2
#define BME280_REG_CTRL_MEAS      0xF4
#define BME280_REG_CONFIG         0xF5
#define BME280_REG_PRESS_MSB      0xF7  /* 0xF7..0xFE: press(3) temp(3) hum(2) */

/* Calibration registers */
#define BME280_REG_CALIB00        0x88  /* 0x88..0x9F: T/P calib */
#define BME280_REG_CALIB26        0xE1  /* 0xE1..0xF0: H calib    */

/* ctrl_meas field masks */
#define BME280_OSRS_T_MASK        GENMASK(7, 5)
#define BME280_OSRS_P_MASK        GENMASK(4, 2)
#define BME280_MODE_MASK          GENMASK(1, 0)
#define BME280_MODE_FORCED         0x01
#define BME280_MODE_NORMAL         0x03
#define BME280_OSRS_x1             0x01
#define BME280_OSRS_x2             0x02
#define BME280_OSRS_x4             0x03

/* ctrl_hum */
#define BME280_OSRS_H_MASK        GENMASK(2, 0)

/* status */
#define BME280_STATUS_MEASURING   BIT(3)

/* ─── Calibration data ──────────────────────────────────────────────── */
struct bme280_calib {
	/* Temperature */
	u16 T1;
	s16 T2, T3;
	/* Pressure */
	u16 P1;
	s16 P2, P3, P4, P5, P6, P7, P8, P9;
	/* Humidity */
	u8  H1;
	s16 H2;
	u8  H3;
	s16 H4, H5;
	s8  H6;
};

/* ─── Per-device state ──────────────────────────────────────────────── */
struct bme280_data {
	struct i2c_client  *client;
	struct regmap      *regmap;
	struct bme280_calib calib;
	struct mutex        lock;

	/* Raw ADC words (filled by read_raw / trigger handler) */
	s32 adc_T, adc_P, adc_H;

	/*
	 * IIO triggered-buffer scan: [press(s32), temp(s32), hum(s32), ts(s64)]
	 * Must be naturally aligned — place s64 last, pad if needed.
	 */
	struct {
		s32 press;
		s32 temp;
		s32 hum;
		s64 timestamp __aligned(8);
	} scan;
};

/* ─── regmap config ─────────────────────────────────────────────────── */
static const struct regmap_config bme280_regmap_config = {
	.reg_bits  = 8,
	.val_bits  = 8,
	.max_register = 0xF6,
};

/* ─── Calibration loading ───────────────────────────────────────────── */
static int bme280_read_calib(struct bme280_data *data)
{
	struct bme280_calib *c = &data->calib;
	u8 buf[26];
	int ret;

	/* Temperature + Pressure: 0x88..0xA1 */
	ret = regmap_bulk_read(data->regmap, BME280_REG_CALIB00, buf, 24);
	if (ret)
		return ret;

	c->T1 = get_unaligned_le16(&buf[0]);
	c->T2 = (s16)get_unaligned_le16(&buf[2]);
	c->T3 = (s16)get_unaligned_le16(&buf[4]);
	c->P1 = get_unaligned_le16(&buf[6]);
	c->P2 = (s16)get_unaligned_le16(&buf[8]);
	c->P3 = (s16)get_unaligned_le16(&buf[10]);
	c->P4 = (s16)get_unaligned_le16(&buf[12]);
	c->P5 = (s16)get_unaligned_le16(&buf[14]);
	c->P6 = (s16)get_unaligned_le16(&buf[16]);
	c->P7 = (s16)get_unaligned_le16(&buf[18]);
	c->P8 = (s16)get_unaligned_le16(&buf[20]);
	c->P9 = (s16)get_unaligned_le16(&buf[22]);

	/* H1 at 0xA1 */
	ret = regmap_bulk_read(data->regmap, 0xA1, buf, 1);
	if (ret)
		return ret;
	c->H1 = buf[0];

	/* Humidity: 0xE1..0xE7 */
	ret = regmap_bulk_read(data->regmap, BME280_REG_CALIB26, buf, 7);
	if (ret)
		return ret;

	c->H2 = (s16)get_unaligned_le16(&buf[0]);
	c->H3 = buf[2];
	c->H4 = (s16)((buf[3] << 4) | (buf[4] & 0x0F));
	c->H5 = (s16)((buf[5] << 4) | (buf[4] >> 4));
	c->H6 = (s8)buf[6];

	return 0;
}

/* ─── Compensation (from Bosch datasheet Section 4.2.3) ────────────── */

/* Returns temperature in DegC * 100, sets t_fine */
static s32 bme280_compensate_temp(struct bme280_data *data, s32 *t_fine_out)
{
	struct bme280_calib *c = &data->calib;
	s32 var1, var2, T;

	var1 = (((data->adc_T >> 3) - ((s32)c->T1 << 1)) * (s32)c->T2) >> 11;
	var2 = (((((data->adc_T >> 4) - (s32)c->T1) *
		  ((data->adc_T >> 4) - (s32)c->T1)) >> 12) * (s32)c->T3) >> 14;

	*t_fine_out = var1 + var2;
	T = (*t_fine_out * 5 + 128) >> 8;  /* 0.01 DegC units */
	return T;
}

/* Returns pressure in Pa * 256 (Q24.8 fixed-point) */
static u32 bme280_compensate_press(struct bme280_data *data, s32 t_fine)
{
	struct bme280_calib *c = &data->calib;
	s64 var1, var2, p;

	var1 = (s64)t_fine - 128000;
	var2 = var1 * var1 * (s64)c->P6;
	var2 += (var1 * (s64)c->P5) << 17;
	var2 += (s64)c->P4 << 35;
	var1 = ((var1 * var1 * (s64)c->P3) >> 8) + ((var1 * (s64)c->P2) << 12);
	var1 = (((s64)1 << 47) + var1) * (s64)c->P1 >> 33;

	if (var1 == 0)
		return 0;

	p = 1048576 - data->adc_P;
	p = (((p << 31) - var2) * 3125) / var1;
	var1 = ((s64)c->P9 * (p >> 13) * (p >> 13)) >> 25;
	var2 = ((s64)c->P8 * p) >> 19;
	p = ((p + var1 + var2) >> 8) + ((s64)c->P7 << 4);

	return (u32)p;
}

/* Returns humidity in %rH * 1024 (Q22.10 fixed-point) */
static u32 bme280_compensate_hum(struct bme280_data *data, s32 t_fine)
{
	struct bme280_calib *c = &data->calib;
	s32 x;

	x = t_fine - 76800;
	x = ((((data->adc_H << 14) - ((s32)c->H4 << 20) - ((s32)c->H5 * x)) +
	      16384) >> 15) *
	    (((((((x * (s32)c->H6) >> 10) *
		 (((x * (s32)c->H3) >> 11) + 32768)) >> 10) +
	       2097152) * (s32)c->H2 + 8192) >> 14);

	x -= ((((x >> 15) * (x >> 15)) >> 7) * (s32)c->H1) >> 4;
	x  = clamp(x, 0, 419430400);

	return (u32)(x >> 12);
}

/* ─── Forced-mode measurement trigger ──────────────────────────────── */
static int bme280_trigger_measurement(struct bme280_data *data)
{
	unsigned int status;
	int ret, retries = 10;
	u8 ctrl;

	/* osrs_t x1, osrs_p x1, forced mode */
	ctrl = FIELD_PREP(BME280_OSRS_T_MASK, BME280_OSRS_x1) |
	       FIELD_PREP(BME280_OSRS_P_MASK, BME280_OSRS_x1) |
	       FIELD_PREP(BME280_MODE_MASK,   BME280_MODE_FORCED);

	ret = regmap_write(data->regmap, BME280_REG_CTRL_MEAS, ctrl);
	if (ret)
		return ret;

	/* Poll until measuring bit clears (typ. 2 ms, max ~10 ms) */
	do {
		usleep_range(2000, 3000);
		ret = regmap_read(data->regmap, BME280_REG_STATUS, &status);
		if (ret)
			return ret;
	} while ((status & BME280_STATUS_MEASURING) && --retries);

	return retries ? 0 : -ETIMEDOUT;
}

/* ─── Read raw burst (0xF7..0xFE) ──────────────────────────────────── */
static int bme280_read_burst(struct bme280_data *data)
{
	u8 buf[8];
	int ret;

	ret = bme280_trigger_measurement(data);
	if (ret)
		return ret;

	ret = regmap_bulk_read(data->regmap, BME280_REG_PRESS_MSB, buf, 8);
	if (ret)
		return ret;

	data->adc_P = ((s32)buf[0] << 12) | ((s32)buf[1] << 4) | (buf[2] >> 4);
	data->adc_T = ((s32)buf[3] << 12) | ((s32)buf[4] << 4) | (buf[5] >> 4);
	data->adc_H = ((s32)buf[6] << 8)  |  (s32)buf[7];

	return 0;
}

/* ─── IIO channel definitions ───────────────────────────────────────── */
static const struct iio_chan_spec bme280_channels[] = {
	{
		.type             = IIO_TEMP,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.scan_index       = 1,
		.scan_type        = { .sign = 's', .realbits = 32,
				      .storagebits = 32, .endianness = IIO_CPU },
	},
	{
		.type             = IIO_PRESSURE,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.scan_index       = 0,
		.scan_type        = { .sign = 'u', .realbits = 32,
				      .storagebits = 32, .endianness = IIO_CPU },
	},
	{
		.type             = IIO_HUMIDITYRELATIVE,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.scan_index       = 2,
		.scan_type        = { .sign = 'u', .realbits = 32,
				      .storagebits = 32, .endianness = IIO_CPU },
	},
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

/* ─── IIO read_raw ──────────────────────────────────────────────────── */
static int bme280_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct bme280_data *data = iio_priv(indio_dev);
	s32 t_fine;
	int ret;

	if (mask != IIO_CHAN_INFO_PROCESSED)
		return -EINVAL;

	mutex_lock(&data->lock);
	ret = bme280_read_burst(data);
	if (ret) {
		mutex_unlock(&data->lock);
		return ret;
	}

	switch (chan->type) {
	case IIO_TEMP:
		/* DegC * 100 → report as milli-DegC: *val = degC, *val2 = frac */
		*val  = bme280_compensate_temp(data, &t_fine);
		mutex_unlock(&data->lock);
		/* IIO_VAL_INT: value in 0.01 C units — document in _scale attr */
		return IIO_VAL_INT;

	case IIO_PRESSURE:
		bme280_compensate_temp(data, &t_fine);  /* needed for t_fine */
		*val  = bme280_compensate_press(data, t_fine);
		mutex_unlock(&data->lock);
		return IIO_VAL_INT;

	case IIO_HUMIDITYRELATIVE:
		bme280_compensate_temp(data, &t_fine);
		*val  = bme280_compensate_hum(data, t_fine);
		mutex_unlock(&data->lock);
		return IIO_VAL_INT;

	default:
		mutex_unlock(&data->lock);
		return -EINVAL;
	}
}

static const struct iio_info bme280_iio_info = {
	.read_raw = bme280_read_raw,
};

/* ─── Triggered buffer handler ──────────────────────────────────────── */
static irqreturn_t bme280_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev      *indio_dev = pf->indio_dev;
	struct bme280_data  *data = iio_priv(indio_dev);
	s32 t_fine;
	int ret;

	mutex_lock(&data->lock);

	ret = bme280_read_burst(data);
	if (ret)
		goto done;

	bme280_compensate_temp(data, &t_fine);

	if (test_bit(0, indio_dev->active_scan_mask))
		data->scan.press = bme280_compensate_press(data, t_fine);
	if (test_bit(1, indio_dev->active_scan_mask))
		data->scan.temp  = bme280_compensate_temp(data, &t_fine);
	if (test_bit(2, indio_dev->active_scan_mask))
		data->scan.hum   = bme280_compensate_hum(data, t_fine);

	iio_push_to_buffers_with_timestamp(indio_dev, &data->scan,
					   iio_get_time_ns(indio_dev));

done:
	mutex_unlock(&data->lock);
	iio_trigger_notify_done(indio_dev->trig);
	return IRQ_HANDLED;
}

/* ─── I2C probe / remove ────────────────────────────────────────────── */
static int bme280_probe(struct i2c_client *client)
{
	struct iio_dev     *indio_dev;
	struct bme280_data *data;
	unsigned int chip_id;
	int ret;

	indio_dev = devm_iio_device_alloc(&client->dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);
	i2c_set_clientdata(client, indio_dev);

	data->regmap = devm_regmap_init_i2c(client, &bme280_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(&client->dev, PTR_ERR(data->regmap),
				     "regmap init failed\n");

	/* Verify chip ID */
	ret = regmap_read(data->regmap, BME280_REG_CHIP_ID, &chip_id);
	if (ret)
		return dev_err_probe(&client->dev, ret, "chip ID read failed\n");

	if (chip_id != BME280_CHIP_ID)
		return dev_err_probe(&client->dev, -ENODEV,
				     "unexpected chip ID 0x%02x (want 0x%02x)\n",
				     chip_id, BME280_CHIP_ID);

	/* Soft reset */
	ret = regmap_write(data->regmap, BME280_REG_RESET, BME280_RESET_WORD);
	if (ret)
		return ret;
	msleep(10);

	/* Load calibration */
	ret = bme280_read_calib(data);
	if (ret)
		return dev_err_probe(&client->dev, ret, "calib read failed\n");

	/* Enable humidity (must write ctrl_hum BEFORE ctrl_meas) */
	ret = regmap_write(data->regmap, BME280_REG_CTRL_HUM,
			   FIELD_PREP(BME280_OSRS_H_MASK, BME280_OSRS_x1));
	if (ret)
		return ret;

	/* IIO device setup */
	indio_dev->name     = "bme280";
	indio_dev->info     = &bme280_iio_info;
	indio_dev->channels = bme280_channels;
	indio_dev->num_channels = ARRAY_SIZE(bme280_channels);
	indio_dev->modes    = INDIO_DIRECT_MODE | INDIO_BUFFER_TRIGGERED;

	ret = devm_iio_triggered_buffer_setup(&client->dev, indio_dev,
					      iio_pollfunc_store_time,
					      bme280_trigger_handler, NULL);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "triggered buffer setup failed\n");

	ret = devm_iio_device_register(&client->dev, indio_dev);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "IIO device register failed\n");

	dev_info(&client->dev,
		 "BME280 registered (chip_id=0x%02x, addr=0x%02x)\n",
		 chip_id, client->addr);
	return 0;
}

/* ─── Device tree / I2C table ───────────────────────────────────────── */
static const struct of_device_id bme280_of_match[] = {
	{ .compatible = "bosch,bme280" },
	{ }
};
MODULE_DEVICE_TABLE(of, bme280_of_match);

static const struct i2c_device_id bme280_id[] = {
	{ "bme280", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bme280_id);

static struct i2c_driver bme280_driver = {
	.driver = {
		.name          = "bme280_iio",
		.of_match_table = bme280_of_match,
	},
	.probe    = bme280_probe,
	.id_table = bme280_id,
};
module_i2c_driver(bme280_driver);

MODULE_AUTHOR("Dev Aryan <devaryan7766@gmail.com>");
MODULE_DESCRIPTION("Bosch BME280 IIO driver — temperature, pressure, humidity");
MODULE_LICENSE("GPL v2");
