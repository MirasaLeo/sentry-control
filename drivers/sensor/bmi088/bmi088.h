/*
 * Copyright (c) 2024 Bosch BMI088 Driver
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_BMI088_H_
#define ZEPHYR_DRIVERS_SENSOR_BMI088_H_

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

/* Accelerometer Registers */
#define BMI088_ACC_CHIP_ID 0x00
#define BMI088_ACC_ERR_REG 0x02
#define BMI088_ACC_STATUS 0x03
#define BMI088_ACC_X_LSB 0x12
#define BMI088_ACC_X_MSB 0x13
#define BMI088_ACC_Y_LSB 0x14
#define BMI088_ACC_Y_MSB 0x15
#define BMI088_ACC_Z_LSB 0x16
#define BMI088_ACC_Z_MSB 0x17
#define BMI088_ACC_SENSORTIME_0 0x18
#define BMI088_ACC_SENSORTIME_1 0x19
#define BMI088_ACC_SENSORTIME_2 0x1A
#define BMI088_ACC_INT_STAT_1 0x1D
#define BMI088_ACC_TEMP_MSB 0x22
#define BMI088_ACC_TEMP_LSB 0x23
#define BMI088_ACC_CONF 0x40
#define BMI088_ACC_RANGE 0x41
#define BMI088_ACC_INT1_IO_CTRL 0x53
#define BMI088_ACC_INT2_IO_CTRL 0x54
#define BMI088_ACC_INT_MAP_DATA 0x58
#define BMI088_ACC_SELF_TEST 0x6D
#define BMI088_ACC_PWR_CONF 0x7C
#define BMI088_ACC_PWR_CTRL 0x7D
#define BMI088_ACC_SOFTRESET 0x7E

#define BMI088_ACC_CHIP_ID_VAL 0x1E
#define BMI088_ACC_SOFTRESET_CMD 0xB6

/* Gyroscope Registers */
#define BMI088_GYRO_CHIP_ID 0x00
#define BMI088_GYRO_RATE_X_LSB 0x02
#define BMI088_GYRO_RATE_X_MSB 0x03
#define BMI088_GYRO_RATE_Y_LSB 0x04
#define BMI088_GYRO_RATE_Y_MSB 0x05
#define BMI088_GYRO_RATE_Z_LSB 0x06
#define BMI088_GYRO_RATE_Z_MSB 0x07
#define BMI088_GYRO_INT_STAT_1 0x0A
#define BMI088_GYRO_RANGE 0x0F
#define BMI088_GYRO_BANDWIDTH 0x10
#define BMI088_GYRO_LPM1 0x11
#define BMI088_GYRO_SOFTRESET 0x14
#define BMI088_GYRO_INT_CTRL 0x15
#define BMI088_GYRO_INT3_INT4_IO_CONF 0x16
#define BMI088_GYRO_INT3_INT4_IO_MAP 0x18
#define BMI088_GYRO_SELF_TEST 0x3C

#define BMI088_GYRO_CHIP_ID_VAL 0x0F
#define BMI088_GYRO_SOFTRESET_CMD 0xB6

#define BMI088_TYPE_ACCEL 0
#define BMI088_TYPE_GYRO 1

struct bmi088_cfg {
    struct spi_dt_spec spi;
    struct gpio_dt_spec int_gpio;
    uint8_t type;
    uint8_t range_idx;
    uint8_t odr_idx;
    uint8_t bandwidth_idx;
};

struct bmi088_data {
    struct k_mutex lock;
    struct k_sem data_sem;

    int16_t acc_x, acc_y, acc_z, temp;
    int16_t gyro_x, gyro_y, gyro_z;

#ifdef CONFIG_BMI088_TRIGGER
    struct gpio_callback gpio_cb;
    struct sensor_trigger data_ready_trigger;
    sensor_trigger_handler_t handler_drdy;
    const struct device* dev;

#if defined(CONFIG_BMI088_TRIGGER_OWN_THREAD)
    struct k_sem gpio_sem;
    struct k_thread thread;
    K_KERNEL_STACK_MEMBER(thread_stack, CONFIG_BMI088_THREAD_STACK_SIZE);
#elif defined(CONFIG_BMI088_TRIGGER_GLOBAL_THREAD)
    struct k_work work;
#endif
#endif /* CONFIG_BMI088_TRIGGER */
};

/* SPI Helpers */
int bmi088_reg_read(const struct device* dev, uint8_t reg, uint8_t* data, uint16_t len);
int bmi088_reg_write(const struct device* dev, uint8_t reg, uint8_t val);
int bmi088_reg_update(const struct device* dev, uint8_t reg, uint8_t mask, uint8_t val);

#endif /* ZEPHYR_DRIVERS_SENSOR_BMI088_H_ */
