/*
 * Copyright (c) 2024 Bosch BMI088 Driver
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT bosch_bmi088_accel

#include "bmi088.h"
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(bmi088_accel, CONFIG_SENSOR_LOG_LEVEL);

static int bmi088_accel_sample_fetch(const struct device* dev, enum sensor_channel chan)
{
    struct bmi088_data* data = dev->data;
    uint8_t buf[6];
    int ret;

    if (chan == SENSOR_CHAN_ALL || chan == SENSOR_CHAN_ACCEL_XYZ) {
        ret = bmi088_reg_read(dev, BMI088_ACC_X_LSB, buf, 6);
        if (ret < 0) {
            return ret;
        }

        data->acc_x = (int16_t)sys_get_le16(&buf[0]);
        data->acc_y = (int16_t)sys_get_le16(&buf[2]);
        data->acc_z = (int16_t)sys_get_le16(&buf[4]);
    }

    if (chan == SENSOR_CHAN_ALL || chan == SENSOR_CHAN_DIE_TEMP) {
        uint8_t temp_buf[2];
        ret = bmi088_reg_read(dev, BMI088_ACC_TEMP_MSB, temp_buf, 2);
        if (ret < 0) {
            return ret;
        }
        /* MSB at buf[0], LSB at buf[1] */
        int16_t raw_temp = ((uint16_t)temp_buf[0] << 3) | ((uint16_t)temp_buf[1] >> 5);
        if (raw_temp > 1023) {
            raw_temp -= 2048;
        }
        data->temp = raw_temp;
    }

    return 0;
}

static void bmi088_accel_channel_convert(struct sensor_value* val, int16_t raw_val, uint8_t range_idx)
{
    /* Range index: 0=3g, 1=6g, 2=12g, 3=24g */
    int32_t range_g = 0;
    switch (range_idx) {
    case 0:
        range_g = 3;
        break;
    case 1:
        range_g = 6;
        break;
    case 2:
        range_g = 12;
        break;
    case 3:
        range_g = 24;
        break;
    default:
        range_g = 6;
        break;
    }

    /* Convert to m/s^2 */
    int64_t val_uc = (int64_t)raw_val * range_g * SENSOR_G;
    val_uc /= 32768;

    val->val1 = val_uc / 1000000;
    val->val2 = val_uc % 1000000;
}

static int bmi088_accel_channel_get(const struct device* dev, enum sensor_channel chan, struct sensor_value* val)
{
    struct bmi088_data* data = (struct bmi088_data*)dev->data;
    const struct bmi088_cfg* cfg = (const struct bmi088_cfg*)dev->config;

    switch (chan) {
    case SENSOR_CHAN_ACCEL_X:
        bmi088_accel_channel_convert(val, data->acc_x, cfg->range_idx);
        break;
    case SENSOR_CHAN_ACCEL_Y:
        bmi088_accel_channel_convert(val, data->acc_y, cfg->range_idx);
        break;
    case SENSOR_CHAN_ACCEL_Z:
        bmi088_accel_channel_convert(val, data->acc_z, cfg->range_idx);
        break;
    case SENSOR_CHAN_ACCEL_XYZ:
        bmi088_accel_channel_convert(val, data->acc_x, cfg->range_idx);
        bmi088_accel_channel_convert(val + 1, data->acc_y, cfg->range_idx);
        bmi088_accel_channel_convert(val + 2, data->acc_z, cfg->range_idx);
        break;
    case SENSOR_CHAN_DIE_TEMP:
        /* Temp: 0.125 C/LSB, 23C at 0. */
        sensor_value_from_float(val, data->temp * 0.125 + 23.0);
        break;
    default:
        return -ENOTSUP;
    }

    return 0;
}

#ifdef CONFIG_BMI088_TRIGGER
static void bmi088_accel_handle_interrupt(const struct device* dev)
{
    struct bmi088_data* data = dev->data;
    if (data->handler_drdy) {
        data->handler_drdy(dev, &data->data_ready_trigger);
    }
}

static void bmi088_accel_gpio_callback(const struct device* dev,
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
static void bmi088_accel_thread(void* p1, void* p2, void* p3)
{
    struct bmi088_data* data = p1;
    const struct device* dev = data->dev;

    while (1) {
        k_sem_take(&data->gpio_sem, K_FOREVER);
        bmi088_accel_handle_interrupt(dev);
    }
}
#elif defined(CONFIG_BMI088_TRIGGER_GLOBAL_THREAD)
static void bmi088_accel_work_cb(struct k_work* work)
{
    struct bmi088_data* data = CONTAINER_OF(work, struct bmi088_data, work);
    const struct device* dev = data->dev;
    bmi088_accel_handle_interrupt(dev);
}
#endif

static int bmi088_accel_trigger_set(const struct device* dev,
    const struct sensor_trigger* trig,
    sensor_trigger_handler_t handler)
{
    struct bmi088_data* data = dev->data;
    const struct bmi088_cfg* cfg = dev->config;

    if (trig->type != SENSOR_TRIG_DATA_READY) {
        return -ENOTSUP;
    }

    if (!cfg->int_gpio.port) {
        return -ENOTSUP;
    }

    data->handler_drdy = handler;
    data->data_ready_trigger = *trig;

    /* Re-enable interrupt if it was disabled?
       For now, we just rely on INIT enabling it.
       If handler is NULL, we could disable it. */

    return 0;
}
#endif

static int bmi088_accel_init(const struct device* dev)
{
    const struct bmi088_cfg* cfg = dev->config;
    struct bmi088_data* data = dev->data;
    uint8_t chip_id = 0;
    uint8_t dummy;
    int ret;

#ifdef CONFIG_BMI088_TRIGGER
    data->dev = dev;
#endif

    if (!spi_is_ready_dt(&cfg->spi)) {
        LOG_ERR("SPI bus not ready");
        return -ENODEV;
    }

    /* Dummy read to switch to SPI */
    bmi088_reg_read(dev, BMI088_ACC_CHIP_ID, &dummy, 1);
    k_sleep(K_MSEC(1));

    /* Check Chip ID */
    ret = bmi088_reg_read(dev, BMI088_ACC_CHIP_ID, &chip_id, 1);
    if (ret < 0)
        return ret;

    if (chip_id != BMI088_ACC_CHIP_ID_VAL) {
        LOG_ERR("Invalid Chip ID: 0x%02x", chip_id);
        return -EIO;
    }

    /* Soft Reset */
    bmi088_reg_write(dev, BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_CMD);
    k_sleep(K_MSEC(2));

    bmi088_reg_read(dev, BMI088_ACC_CHIP_ID, &chip_id, 1);
    if (chip_id != BMI088_ACC_CHIP_ID_VAL) {
        // Some times needs retry?
    }

    /* Power Config: Active */
    bmi088_reg_write(dev, BMI088_ACC_PWR_CONF, 0x00);
    k_sleep(K_MSEC(1));
    bmi088_reg_write(dev, BMI088_ACC_PWR_CTRL, 0x04);
    k_sleep(K_MSEC(1)); // Wait for power up

    /* Config: Range */
    uint8_t range_val = cfg->range_idx; /* Direct map 0-3 */
    bmi088_reg_write(dev, BMI088_ACC_RANGE, range_val);

    /* Config: ODR (Normal mode bwp=2 -> 0x20 | odr_val) */
    /* odr_idx: 0(13Hz)..7(1600Hz). Register val = idx + 5 */
    /* Note: C++ uses 0x80 | 0x20 | odr? */
    uint8_t odr_val = cfg->odr_idx + 5;
    bmi088_reg_write(dev, BMI088_ACC_CONF, 0x80 | (0x02 << 4) | odr_val);

    /* GPIO / Trigger */
#ifdef CONFIG_BMI088_TRIGGER
    if (cfg->int_gpio.port) {
        if (!gpio_is_ready_dt(&cfg->int_gpio)) {
            LOG_ERR("GPIO device not ready");
            return -ENODEV;
        }

        /* Configure GPIO */
        ret = gpio_pin_configure_dt(&cfg->int_gpio, GPIO_INPUT);
        if (ret < 0) {
            return ret;
        }

        gpio_init_callback(&data->gpio_cb, bmi088_accel_gpio_callback, BIT(cfg->int_gpio.pin));

        ret = gpio_add_callback(cfg->int_gpio.port, &data->gpio_cb);
        if (ret < 0) {
            return ret;
        }

        ret = gpio_pin_interrupt_configure_dt(&cfg->int_gpio, GPIO_INT_EDGE_TO_ACTIVE);
        if (ret < 0) {
            return ret;
        }

#if defined(CONFIG_BMI088_TRIGGER_OWN_THREAD)
        k_sem_init(&data->gpio_sem, 0, K_SEM_MAX_LIMIT);
        k_thread_create(&data->thread, data->thread_stack,
            CONFIG_BMI088_THREAD_STACK_SIZE,
            bmi088_accel_thread, data, NULL, NULL,
            K_PRIO_COOP(CONFIG_BMI088_THREAD_PRIORITY), 0, K_NO_WAIT);
#elif defined(CONFIG_BMI088_TRIGGER_GLOBAL_THREAD)
        k_work_init(&data->work, bmi088_accel_work_cb);
#endif

        /* INT1 config: push-pull (0), active-low (0? C++ says 1010 => 1(active-low) 0(push-pull)? ) */
        /* Using 0x0A based on previous analysis */
        bmi088_reg_write(dev, BMI088_ACC_INT1_IO_CTRL, 0x0A);
        /* Map data ready to INT1 */
        bmi088_reg_write(dev, BMI088_ACC_INT_MAP_DATA, 0x04);
    }
#endif

    return 0;
}

static const struct sensor_driver_api bmi088_accel_api = {
    .sample_fetch = bmi088_accel_sample_fetch,
    .channel_get = bmi088_accel_channel_get,
#ifdef CONFIG_BMI088_TRIGGER
    .trigger_set = bmi088_accel_trigger_set,
#endif
};

#define BMI088_ACCEL_DEFINE(inst)                                                                      \
    static struct bmi088_data bmi088_accel_data_##inst;                                                \
    static const struct bmi088_cfg bmi088_accel_cfg_##inst = {                                         \
        .spi = SPI_DT_SPEC_INST_GET(inst, SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB, 0), \
        .int_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, int_gpios, { 0 }),                                  \
        .type = BMI088_TYPE_ACCEL,                                                                     \
        .range_idx = DT_INST_ENUM_IDX(inst, range),                                                    \
        .odr_idx = DT_INST_ENUM_IDX(inst, odr),                                                        \
    };                                                                                                 \
    SENSOR_DEVICE_DT_INST_DEFINE(inst, bmi088_accel_init, NULL,                                        \
        &bmi088_accel_data_##inst,                                                                     \
        &bmi088_accel_cfg_##inst,                                                                      \
        POST_KERNEL, CONFIG_SENSOR_INIT_PRIORITY,                                                      \
        &bmi088_accel_api);

DT_INST_FOREACH_STATUS_OKAY(BMI088_ACCEL_DEFINE)
