#define DT_DRV_COMPAT avago_a320

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(a320, CONFIG_INPUT_LOG_LEVEL);

#define A320_REG_MOTION     0x02
#define A320_REG_DELTA_X    0x03
#define A320_REG_DELTA_Y    0x04
#define A320_REG_SQUAL      0x05
#define A320_REG_SOFT_RESET 0x3A
#define A320_REG_OFN_ENGINE 0x60

/* Сниженный порог качества контакта: отсекает воздух, но пропускает лёгкое касание */
#define A320_MIN_SQUAL      8

struct a320_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec irq_gpio;
};

struct a320_data {
    const struct device *dev;
    struct gpio_callback irq_cb;
    struct k_work work;
};

static void a320_work_handler(struct k_work *work) {
    struct a320_data *data = CONTAINER_OF(work, struct a320_data, work);
    const struct a320_config *cfg = data->dev->config;
    uint8_t motion = 0, squal = 0;
    int8_t dx = 0, dy = 0;

    /* Вычитываем буфер в цикле до тех пор, пока датчик удерживает линию прерывания */
    while (gpio_pin_get_dt(&cfg->irq_gpio) > 0) {
        if (i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &motion) < 0) {
            break;
        }

        i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, (uint8_t *)&dx);
        i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, (uint8_t *)&dy);
        i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_SQUAL, &squal);

        if ((motion & 0x80) && (squal >= A320_MIN_SQUAL)) {
            if (dx != 0) {
                input_report_rel(data->dev, INPUT_REL_X, dx, (dy == 0), K_FOREVER);
            }
            if (dy != 0) {
                input_report_rel(data->dev, INPUT_REL_Y, dy, true, K_FOREVER);
            }
        } else {
            /* Если движения больше нет, но пин не отпустился — выходим, чтобы не зациклиться */
            if (!(motion & 0x80)) {
                break;
            }
        }
    }
}

static void a320_irq_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
    struct a320_data *data = CONTAINER_OF(cb, struct a320_data, irq_cb);
    k_work_submit(&data->work);
}

static int a320_init(const struct device *dev) {
    const struct a320_config *cfg = dev->config;
    struct a320_data *data = dev->data;
    uint8_t dummy = 0;

    if (!i2c_is_ready_dt(&cfg->i2c) || !gpio_is_ready_dt(&cfg->irq_gpio)) {
        return -ENODEV;
    }

    data->dev = dev;
    k_work_init(&data->work, a320_work_handler);

    /* 1. Мягкий сброс чипа A320 */
    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_SOFT_RESET, 0x5A);
    k_msleep(50);

    /* 2. Включаем встроенный OFN-движок (подавление шумов и авто-детекция пальца) */
    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_OFN_ENGINE, 0xE4);
    k_msleep(10);

    /* 3. Очищаем стартовый буфер */
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &dummy);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, &dummy);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, &dummy);

    gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
    gpio_init_callback(&data->irq_cb, a320_irq_callback, BIT(cfg->irq_gpio.pin));
    gpio_add_callback(cfg->irq_gpio.port, &data->irq_cb);
    gpio_pin_interrupt_configure_dt(&cfg->irq_gpio, GPIO_INT_EDGE_TO_ACTIVE);

    if (gpio_pin_get_dt(&cfg->irq_gpio) > 0) {
        k_work_submit(&data->work);
    }

    return 0;
}

#define A320_DEFINE(inst)                                                      \
    static struct a320_data a320_data_##inst;                                  \
    static const struct a320_config a320_config_##inst = {                     \
        .i2c = I2C_DT_SPEC_INST_GET(inst),                                     \
        .irq_gpio = GPIO_DT_SPEC_INST_GET(inst, irq_gpios),                    \
    };                                                                         \
    DEVICE_DT_INST_DEFINE(inst, a320_init, NULL, &a320_data_##inst,            \
                          &a320_config_##inst, POST_KERNEL,                    \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(A320_DEFINE)
#define DT_DRV_COMPAT avago_a320

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(a320, CONFIG_INPUT_LOG_LEVEL);

#define A320_REG_MOTION     0x02
#define A320_REG_DELTA_X    0x03
#define A320_REG_DELTA_Y    0x04
#define A320_REG_SQUAL      0x05
#define A320_REG_SOFT_RESET 0x3A
#define A320_REG_OFN_ENGINE 0x60

/* Сниженный порог качества контакта: отсекает воздух, но пропускает лёгкое касание */
#define A320_MIN_SQUAL      8

struct a320_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec irq_gpio;
};

struct a320_data {
    const struct device *dev;
    struct gpio_callback irq_cb;
    struct k_work work;
};

static void a320_work_handler(struct k_work *work) {
    struct a320_data *data = CONTAINER_OF(work, struct a320_data, work);
    const struct a320_config *cfg = data->dev->config;
    uint8_t motion = 0, squal = 0;
    int8_t dx = 0, dy = 0;

    /* Вычитываем буфер в цикле до тех пор, пока датчик удерживает линию прерывания */
    while (gpio_pin_get_dt(&cfg->irq_gpio) > 0) {
        if (i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &motion) < 0) {
            break;
        }

        i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, (uint8_t *)&dx);
        i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, (uint8_t *)&dy);
        i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_SQUAL, &squal);

        if ((motion & 0x80) && (squal >= A320_MIN_SQUAL)) {
            if (dx != 0) {
                input_report_rel(data->dev, INPUT_REL_X, dx, (dy == 0), K_FOREVER);
            }
            if (dy != 0) {
                input_report_rel(data->dev, INPUT_REL_Y, dy, true, K_FOREVER);
            }
        } else {
            /* Если движения больше нет, но пин не отпустился — выходим, чтобы не зациклиться */
            if (!(motion & 0x80)) {
                break;
            }
        }
    }
}

static void a320_irq_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
    struct a320_data *data = CONTAINER_OF(cb, struct a320_data, irq_cb);
    k_work_submit(&data->work);
}

static int a320_init(const struct device *dev) {
    const struct a320_config *cfg = dev->config;
    struct a320_data *data = dev->data;
    uint8_t dummy = 0;

    if (!i2c_is_ready_dt(&cfg->i2c) || !gpio_is_ready_dt(&cfg->irq_gpio)) {
        return -ENODEV;
    }

    data->dev = dev;
    k_work_init(&data->work, a320_work_handler);

    /* 1. Мягкий сброс чипа A320 */
    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_SOFT_RESET, 0x5A);
    k_msleep(50);

    /* 2. Включаем встроенный OFN-движок (подавление шумов и авто-детекция пальца) */
    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_OFN_ENGINE, 0xE4);
    k_msleep(10);

    /* 3. Очищаем стартовый буфер */
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &dummy);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, &dummy);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, &dummy);

    gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
    gpio_init_callback(&data->irq_cb, a320_irq_callback, BIT(cfg->irq_gpio.pin));
    gpio_add_callback(cfg->irq_gpio.port, &data->irq_cb);
    gpio_pin_interrupt_configure_dt(&cfg->irq_gpio, GPIO_INT_EDGE_TO_ACTIVE);

    if (gpio_pin_get_dt(&cfg->irq_gpio) > 0) {
        k_work_submit(&data->work);
    }

    return 0;
}

#define A320_DEFINE(inst)                                                      \
    static struct a320_data a320_data_##inst;                                  \
    static const struct a320_config a320_config_##inst = {                     \
        .i2c = I2C_DT_SPEC_INST_GET(inst),                                     \
        .irq_gpio = GPIO_DT_SPEC_INST_GET(inst, irq_gpios),                    \
    };                                                                         \
    DEVICE_DT_INST_DEFINE(inst, a320_init, NULL, &a320_data_##inst,            \
                          &a320_config_##inst, POST_KERNEL,                    \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(A320_DEFINE)
