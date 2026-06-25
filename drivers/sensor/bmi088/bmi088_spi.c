/*
 * Copyright (c) 2024 Bosch BMI088 Driver
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bmi088.h"

int bmi088_reg_read(const struct device* dev, uint8_t reg, uint8_t* data, uint16_t len)
{
    const struct bmi088_cfg* cfg = dev->config;
    uint8_t buffer_tx[1] = { reg | 0x80 };
    const struct spi_buf tx_buf = { .buf = buffer_tx, .len = 1 };
    const struct spi_buf_set tx = { .buffers = &tx_buf, .count = 1 };

    uint8_t buffer_rx[16];

    int overhead = (cfg->type == BMI088_TYPE_ACCEL) ? 2 : 1;
    int read_total = len + overhead;

    if (read_total > sizeof(buffer_rx)) {
        return -EINVAL;
    }

    struct spi_buf rx_buf = { .buf = buffer_rx, .len = read_total };
    struct spi_buf_set rx = { .buffers = &rx_buf, .count = 1 };

    int ret = spi_transceive_dt(&cfg->spi, &tx, &rx);
    if (ret < 0) {
        return ret;
    }

    memcpy(data, &buffer_rx[overhead], len);

    return 0;
}

int bmi088_reg_write(const struct device* dev, uint8_t reg, uint8_t val)
{
    const struct bmi088_cfg* cfg = dev->config;
    uint8_t cmd[2] = { reg & 0x7F, val };
    const struct spi_buf tx_buf = { .buf = cmd, .len = 2 };
    const struct spi_buf_set tx = { .buffers = &tx_buf, .count = 1 };

    return spi_write_dt(&cfg->spi, &tx);
}

int bmi088_reg_update(const struct device* dev, uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t old_val;
    int ret;

    ret = bmi088_reg_read(dev, reg, &old_val, 1);
    if (ret < 0) {
        return ret;
    }

    uint8_t new_val = (old_val & ~mask) | (val & mask);
    return bmi088_reg_write(dev, reg, new_val);
}
