/*
 * Copyright (c) 2024 Bosch BMI088 Driver
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT bosch_bmi088_gyro

#include "bmi088.h"
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(bmi088_gyro, CONFIG_SENSOR_LOG_LEVEL);

static int bmi088_gyro_sample_fetch(const struct device* dev, enum sensor_channel chan)
{
    struct bmi088_data* data = (struct bmi088_data*)dev->data;
    uint8_t buf[6];
    int ret;

    if (chan == SENSOR_CHAN_ALL || chan == SENSOR_CHAN_GYRO_XYZ) {
        ret = bmi088_reg_read(dev, BMI088_GYRO_RATE_X_LSB, buf, 6);
        if (ret < 0) {
            return ret;
        }

        data->gyro_x = (int16_t)sys_get_le16(&buf[0]);
        data->gyro_y = (int16_t)sys_get_le16(&buf[2]);
        data->gyro_z = (int16_t)sys_get_le16(&buf[4]);
    }

    return 0;
}

static void bmi088_gyro_channel_convert(struct sensor_value* val, int16_t raw_val, uint8_t range_idx)
{
    /* Range Map: 0(125)->4, 1(250)->3, 2(500)->2, 3(1000)->1, 4(2000)->0 */
    int32_t range_dps = 125 << range_idx;

    /* val_micro_rad = (int64_t)raw * range_dps * SENSOR_PI / (180 * 32767). */
    int64_t val_uc = (int64_t)raw_val * range_dps * SENSOR_PI;
    val_uc /= (180LL * 32767LL);

    val->val1 = val_uc / 1000000;
    val->val2 = val_uc % 1000000;
}

static int bmi088_gyro_channel_get(const struct device* dev, enum sensor_channel chan, struct sensor_value* val)
{
    struct bmi088_data* data = (struct bmi088_data*)dev->data;
    const struct bmi088_cfg* cfg = (const struct bmi088_cfg*)dev->config;

    switch (chan) {
    case SENSOR_CHAN_GYRO_X:
        bmi088_gyro_channel_convert(val, data->gyro_x, cfg->range_idx);
        break;
    case SENSOR_CHAN_GYRO_Y:
        bmi088_gyro_channel_convert(val, data->gyro_y, cfg->range_idx);
        break;
    case SENSOR_CHAN_GYRO_Z:
        bmi088_gyro_channel_convert(val, data->gyro_z, cfg->range_idx);
        break;
    case SENSOR_CHAN_GYRO_XYZ:
        bmi088_gyro_channel_convert(val, data->gyro_x, cfg->range_idx);
        bmi088_gyro_channel_convert(val + 1, data->gyro_y, cfg->range_idx);
        bmi088_gyro_channel_convert(val + 2, data->gyro_z, cfg->range_idx);
        break;
    default:
        return -ENOTSUP;
    }

    return 0;
}

static uint8_t bmi088_gyro_get_odr_bw_reg(uint8_t odr_idx, uint8_t bw_idx)
{
    /* ODR indices: 0(100), 1(200), 2(400), 3(1000), 4(2000) */
    /* BW indices: 0(12), 1(23), 2(32), 3(47), 4(64), 5(116), 6(230), 7(532) */

    /* Same logic as before... */
    if (odr_idx == 4) {
        if (bw_idx == 7)
            return 0x00; /* 532 Hz */
        if (bw_idx == 6)
            return 0x01; /* 230 Hz */
    }
    if (odr_idx == 3) {
        if (bw_idx == 5)
            return 0x02; /* 116 Hz */
    }
    if (odr_idx == 2) {
        if (bw_idx == 3)
            return 0x03; /* 47 Hz */
    }
    if (odr_idx == 1) {
        if (bw_idx == 1)
            return 0x04; /* 23 Hz */
        if (bw_idx == 4)
            return 0x06; /* 64 Hz */
    }
    if (odr_idx == 0) {
        if (bw_idx == 0)
            return 0x05; /* 12 Hz */
        if (bw_idx == 2)
            return 0x07; /* 32 Hz */
    }

    LOG_ERR("Unsupported ODR/BW combination: ODR idx %d, BW idx %d", odr_idx, bw_idx);
    return 0x01;
}

#ifdef CONFIG_BMI088_TRIGGER
static void bmi088_gyro_handle_interrupt(const struct device* dev)
{
    struct bmi088_data* data = (struct bmi088_data*)dev->data;
    if (data->handler_drdy) {
        data->handler_drdy(dev, &data->data_ready_trigger);
    }
}

static void bmi088_gyro_gpio_callback(const struct device* dev,
    struct gpio_callback* cb, uint32_t pins)
{
    struct bmi088_data* data = CONTAINER_OF(cb, struct bmi088_data, gpio_cb);

#if defined(CONFIG_BMI088_TRIGGER_OWN_THREAD)
    k_sem_give(&data->gpio_sem);
#elif defined(CONFIG_BMI088_TRIGGER_GLOBAL_THREAD)
    k_work_submit(&data->work);
#endif
}

#if defined(CONFIG_BMI088_TRIGGER_OWN_THREAD)
static void bmi088_gyro_thread(void* p1, void* p2, void* p3)
{
    struct bmi088_data* data = p1;
    const struct device* dev = data->dev;

    while (1) {
        k_sem_take(&data->gpio_sem, K_FOREVER);
        bmi088_gyro_handle_interrupt(dev);
    }
}
#elif defined(CONFIG_BMI088_TRIGGER_GLOBAL_THREAD)
static void bmi088_gyro_work_cb(struct k_work* work)
{
    struct bmi088_data* data = CONTAINER_OF(work, struct bmi088_data, work);
    const struct device* dev = data->dev;
    bmi088_gyro_handle_interrupt(dev);
}
#endif

static int bmi088_gyro_trigger_set(const struct device* dev,
    const struct sensor_trigger* trig,
    sensor_trigger_handler_t handler)
{
    struct bmi088_data* data = (struct bmi088_data*)dev->data; /* Fix cast in C++ if needed, usually implicit in C? No, C allows void*. */
    const struct bmi088_cfg* cfg = (const struct bmi088_cfg*)dev->config;

    if (trig->type != SENSOR_TRIG_DATA_READY) {
        return -ENOTSUP;
    }

    if (!cfg->int_gpio.port) {
        return -ENOTSUP;
    }

    data->handler_drdy = handler;
    data->data_ready_trigger = *trig;

    return 0;
}
#endif

static int bmi088_gyro_init(const struct device* dev)
{
    const struct bmi088_cfg* cfg = (const struct bmi088_cfg*)dev->config;
    struct bmi088_data* data __maybe_unused = (struct bmi088_data*)dev->data;
    uint8_t chip_id = 0;
    int ret __maybe_unused;

#ifdef CONFIG_BMI088_TRIGGER
    data->dev = dev;
#endif

    if (!spi_is_ready_dt(&cfg->spi)) {
        LOG_ERR("SPI bus not ready");
        return -ENODEV;
    }

    /* Reset */
    bmi088_reg_write(dev, BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_CMD);
    k_sleep(K_MSEC(30)); /* Conservative wait */

    bmi088_reg_read(dev, BMI088_GYRO_CHIP_ID, &chip_id, 1);
    if (chip_id != BMI088_GYRO_CHIP_ID_VAL) {
        LOG_ERR("Invalid Chip ID: 0x%02x", chip_id);
        return -EIO;
    }

    /* Config: Bandwidth/ODR */
    uint8_t bw_reg = bmi088_gyro_get_odr_bw_reg(cfg->odr_idx, cfg->bandwidth_idx);
    /* Set Bit 7 = 1 (Enable? C++ sends 0x80 | rate) */
    bmi088_reg_write(dev, BMI088_GYRO_BANDWIDTH, 0x80 | bw_reg);

    /* Config: Range */
    uint8_t range_reg = 4 - cfg->range_idx;
    bmi088_reg_write(dev, BMI088_GYRO_RANGE, range_reg);

    /* Power: Normal */
    bmi088_reg_write(dev, BMI088_GYRO_LPM1, 0x00);

    /* Interrupts */
#ifdef CONFIG_BMI088_TRIGGER
    if (cfg->int_gpio.port) {
        if (!gpio_is_ready_dt(&cfg->int_gpio)) {
            LOG_ERR("GPIO device not ready");
            return -ENODEV;
        }

        /* Configure GPIO */
        ret = gpio_pin_configure_dt(&cfg->int_gpio, GPIO_INPUT);
        if (ret < 0)
            return ret;

        gpio_init_callback(&data->gpio_cb, bmi088_gyro_gpio_callback, BIT(cfg->int_gpio.pin));

        ret = gpio_add_callback(cfg->int_gpio.port, &data->gpio_cb);
        if (ret < 0)
            return ret;

        ret = gpio_pin_interrupt_configure_dt(&cfg->int_gpio, GPIO_INT_EDGE_TO_ACTIVE);
        if (ret < 0)
            return ret;

#if defined(CONFIG_BMI088_TRIGGER_OWN_THREAD)
        k_sem_init(&data->gpio_sem, 0, K_SEM_MAX_LIMIT);
        k_thread_create(&data->thread, data->thread_stack,
            CONFIG_BMI088_THREAD_STACK_SIZE,
            bmi088_gyro_thread, data, NULL, NULL,
            K_PRIO_COOP(CONFIG_BMI088_THREAD_PRIORITY), 0, K_NO_WAIT);
#elif defined(CONFIG_BMI088_TRIGGER_GLOBAL_THREAD)
        k_work_init(&data->work, bmi088_gyro_work_cb);
#endif
        /* Enable New Data Int (Bit 7 of INT_CTRL) */
        bmi088_reg_write(dev, BMI088_GYRO_INT_CTRL, 0x80);

        /* Map to INT3: INT3_INT4_IO_MAP (0x18) = 0x01 (Bit 0 maps Data Ready to INT3) */
        bmi088_reg_write(dev, BMI088_GYRO_INT3_INT4_IO_MAP, 0x01);

        /* IO Conf: Push-pull(0), Active-low(0). 0x00 */
        bmi088_reg_write(dev, BMI088_GYRO_INT3_INT4_IO_CONF, 0x00);
    }
#endif

    return 0;
}

static const struct sensor_driver_api bmi088_gyro_api = {
    .sample_fetch = bmi088_gyro_sample_fetch,
    .channel_get = bmi088_gyro_channel_get,
#ifdef CONFIG_BMI088_TRIGGER
    .trigger_set = bmi088_gyro_trigger_set,
#endif
};

#define BMI088_GYRO_DEFINE(inst)                                                                       \
    static struct bmi088_data bmi088_gyro_data_##inst;                                                 \
    static const struct bmi088_cfg bmi088_gyro_cfg_##inst = {                                          \
        .spi = SPI_DT_SPEC_INST_GET(inst, SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB, 0), \
        .int_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, int_gpios, { 0 }),                                  \
        .type = BMI088_TYPE_GYRO,                                                                      \
        .range_idx = DT_INST_ENUM_IDX(inst, range),                                                    \
        .odr_idx = DT_INST_ENUM_IDX(inst, odr),                                                        \
        .bandwidth_idx = DT_INST_ENUM_IDX(inst, bandwidth),                                            \
    };                                                                                                 \
    SENSOR_DEVICE_DT_INST_DEFINE(inst, bmi088_gyro_init, NULL,                                         \
        &bmi088_gyro_data_##inst,                                                                      \
        &bmi088_gyro_cfg_##inst,                                                                       \
        POST_KERNEL, CONFIG_SENSOR_INIT_PRIORITY,                                                      \
        &bmi088_gyro_api);

DT_INST_FOREACH_STATUS_OKAY(BMI088_GYRO_DEFINE)
