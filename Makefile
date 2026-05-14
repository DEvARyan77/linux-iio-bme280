# SPDX-License-Identifier: GPL-2.0-only
#
# Makefile — BME280 IIO out-of-tree kernel module
#
# Usage:
#   make              — build against running kernel
#   make KDIR=<path>  — build against specific kernel tree
#   make clean        — remove build artifacts
#   make install      — install module (requires root)
#
# On Raspberry Pi, first enable I2C:
#   sudo raspi-config → Interface Options → I2C → Enable
#   sudo reboot
#
# Load after build:
#   sudo insmod bme280_iio.ko
#   dmesg | tail -5          # confirm registration
#   ls /sys/bus/iio/devices/ # find iio:deviceN

KDIR  ?= /lib/modules/$(shell uname -r)/build
PWD   := $(shell pwd)

# Module name & sources
obj-m := bme280_iio.o
bme280_iio-objs := src/bme280_iio.o

# Extra include path for bme280_iio.h
ccflags-y := -I$(src)/include

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f Module.symvers modules.order

install: all
	$(MAKE) -C $(KDIR) M=$(PWD) modules_install
	depmod -A

.PHONY: all clean install
