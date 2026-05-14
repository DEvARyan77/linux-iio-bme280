/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * bme280_iio.h - Bosch BME280 IIO driver — shared definitions
 *
 * Author: Dev Aryan <devaryan7766@gmail.com>
 */

#ifndef _BME280_IIO_H
#define _BME280_IIO_H

/* Default I2C address (SDO low = 0x76, SDO high = 0x77) */
#define BME280_I2C_ADDR_PRIMARY    0x76
#define BME280_I2C_ADDR_SECONDARY  0x77

/*
 * Scale factors for sysfs consumers:
 *
 *   Temperature : raw value is DegC * 100   → divide by 100 for DegC
 *   Pressure    : raw value is Pa  * 256    → divide by 256 for Pa,
 *                                              divide by 256000 for hPa
 *   Humidity    : raw value is %rH * 1024   → divide by 1024 for %rH
 */
#define BME280_TEMP_SCALE_DIV      100
#define BME280_PRESS_SCALE_DIV     256
#define BME280_HUM_SCALE_DIV       1024

#endif /* _BME280_IIO_H */
