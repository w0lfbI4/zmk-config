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
#define A320_REG_SOFT_RESET 0x3A
#define A320_REG_OFN_ENGINE 0x60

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
    uint8_t motion = 0;
    int8_t dx = 0, dy = 0;

    if (i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &motion) == 0) {
        if (motion & 0x80) {
            i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, (uint8_t *)&dx);
            i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, (uint8_t *)&dy);

            if (dx != 0) {
                input_report_rel(data->dev, INPUT_REL_X, dx, (dy == 0), K_FOREVER);
            }
            if (dy != 0) {
                input_report_rel(data->dev, INPUT_REL_Y, dy, true, K_FOREVER);
            }
        }
    }

    /* Снова включаем уровневое прерывание: если датчик ещё держит 0 В, сработает мгновенно */
    gpio_pin_interrupt_configure_dt(&cfg->irq_gpio, GPIO_INT_LEVEL_ACTIVE);
}

static void a320_irq_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
    struct a320_data *data = CONTAINER_OF(cb, struct a320_data, irq_cb);
    const struct a320_config *cfg = data->dev->config;

    /* Отключаем прерывание на время чтения по I2C, чтобы не забить очередь задач */
    gpio_pin_interrupt_configure_dt(&cfg->irq_gpio, GPIO_INT_DISABLE);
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

    /* 2. Включаем OFN-движок без глубокого сна (0xA4 вместо 0xE4 — мгновенный отклик без задержки) */
    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_OFN_ENGINE, 0xA4);
    k_msleep(10);

    /* 3. Очищаем стартовый буфер */
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &dummy);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, &dummy);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, &dummy);

    gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
    gpio_init_callback(&data->irq_cb, a320_irq_callback, BIT(cfg->irq_gpio.pin));
    gpio_add_callback(cfg->irq_gpio.port, &data->irq_cb);
    gpio_pin_interrupt_configure_dt(&cfg->irq_gpio, GPIO_INT_LEVEL_ACTIVE);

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
