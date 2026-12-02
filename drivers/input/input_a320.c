#define DT_DRV_COMPAT avago_a320

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <stdlib.h>

LOG_MODULE_REGISTER(a320, CONFIG_INPUT_LOG_LEVEL);

#define A320_REG_MOTION         0x02
#define A320_REG_DELTA_X        0x03
#define A320_REG_DELTA_Y        0x04
#define A320_REG_SOFT_RESET     0x3A
#define A320_REG_OFN_ENGINE     0x60
#define A320_REG_OFN_RESOLUTION 0x62
#define A320_REG_OFN_SPEED_CTRL 0x63

struct a320_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec irq_gpio;
};

struct a320_data {
    const struct device *dev;
    struct gpio_callback irq_cb;
    struct k_work_delayable work;
    int32_t smooth_x;
    int32_t smooth_y;
    int16_t acc_x;
    int16_t acc_y;
    uint8_t poll_cnt;
    uint8_t idle_ticks;
};

static void a320_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct a320_data *data = CONTAINER_OF(dwork, struct a320_data, work);
    const struct a320_config *cfg = data->dev->config;
    uint8_t motion = 0;
    int8_t dx = 0, dy = 0;

    if (i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &motion) == 0) {
        i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, (uint8_t *)&dx);
        i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, (uint8_t *)&dy);

        if ((motion & 0x80) && (dx != 0 || dy != 0)) {
            /* Плавное ускорение для быстрых движений и точность для медленных */
            int16_t mag = abs(dx) + abs(dy);
            int16_t mult = (mag > 12) ? 3 : ((mag > 5) ? 2 : 1);

            /* Фиксированная точка (x16) для мягкого сглаживания без потери дробных пикселей */
            int32_t target_x = (int32_t)dx * mult * 16;
            int32_t target_y = (int32_t)dy * mult * 16;

            data->smooth_x = (data->smooth_x + target_x) / 2;
            data->smooth_y = (data->smooth_y + target_y) / 2;

            data->acc_x += (int16_t)(data->smooth_x / 16);
            data->acc_y += (int16_t)(data->smooth_y / 16);

            /* Оставляем дробный остаток для следующего кадра */
            data->smooth_x %= 16;
            data->smooth_y %= 16;

            data->idle_ticks = 0;
        } else {
            data->idle_ticks++;
            /* Обнуляем остаток сглаживания при остановке пальца */
            if (data->idle_ticks >= 3) {
                data->smooth_x = 0;
                data->smooth_y = 0;
            }
        }
    } else {
        data->idle_ticks++;
    }

    data->poll_cnt++;

    /* Отправляем пакет раз в 12 мс (3 тика по 4 мс) — идеально в такт Bluetooth */
    if (data->poll_cnt >= 3 || data->idle_ticks >= 8) {
        if (data->acc_x != 0) {
            input_report_rel(data->dev, INPUT_REL_X, data->acc_x, (data->acc_y == 0), K_FOREVER);
        }
        if (data->acc_y != 0) {
            input_report_rel(data->dev, INPUT_REL_Y, data->acc_y, true, K_FOREVER);
        }
        data->acc_x = 0;
        data->acc_y = 0;
        data->poll_cnt = 0;
    }

    if (data->idle_ticks < 8 || gpio_pin_get_dt(&cfg->irq_gpio) > 0) {
        k_work_schedule(&data->work, K_MSEC(4));
    }
}

static void a320_irq_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins) {
    struct a320_data *data = CONTAINER_OF(cb, struct a320_data, irq_cb);
    data->idle_ticks = 0;
    k_work_schedule(&data->work, K_NO_WAIT);
}

static int a320_init(const struct device *dev) {
    const struct a320_config *cfg = dev->config;
    struct a320_data *data = dev->data;
    uint8_t dummy = 0;

    if (!i2c_is_ready_dt(&cfg->i2c) || !gpio_is_ready_dt(&cfg->irq_gpio)) {
        return -ENODEV;
    }

    data->dev = dev;
    data->smooth_x = 0;
    data->smooth_y = 0;
    data->acc_x = 0;
    data->acc_y = 0;
    data->poll_cnt = 0;
    data->idle_ticks = 0;
    k_work_init_delayable(&data->work, a320_work_handler);

    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_SOFT_RESET, 0x5A);
    k_msleep(100);

    /* Включаем OFN + аппаратное сглаживание (0xE4), фиксируем стабильный DPI без скачков (0x04) */
    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_OFN_ENGINE, 0xE4);
    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_OFN_RESOLUTION, 0x1A);
    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_OFN_SPEED_CTRL, 0x04);
    k_msleep(10);

    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &dummy);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, &dummy);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, &dummy);

    gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
    gpio_init_callback(&data->irq_cb, a320_irq_callback, BIT(cfg->irq_gpio.pin));
    gpio_add_callback(cfg->irq_gpio.port, &data->irq_cb);
    gpio_pin_interrupt_configure_dt(&cfg->irq_gpio, GPIO_INT_EDGE_TO_ACTIVE);

    if (gpio_pin_get_dt(&cfg->irq_gpio) > 0) {
        k_work_schedule(&data->work, K_NO_WAIT);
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
