#define DT_DRV_COMPAT avago_a320

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(a320, LOG_LEVEL_INF);

#define A320_REG_MOTION         0x02
#define A320_REG_DELTA_X        0x03
#define A320_REG_LED_CONTROL    0x1A
#define A320_REG_SOFT_RESET     0x3A
#define A320_I2C_AUTO_INC       0x80

struct a320_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec irq_gpio;
    struct gpio_dt_spec reset_gpio;
};

struct a320_data {
    const struct device *dev;
    struct gpio_callback irq_cb;
    struct k_work_delayable work;
    uint8_t idle_ticks;
};

static const uint8_t a320_init_regs[][2] = {
    {0x60, 0xE4}, /* Включение OFN Engine и FPD */
    {0x62, 0x1A}, /* Разрешение 1000 cpi */
    {0x63, 0x0E}, /* Speed Control по даташиту */
    {0x64, 0x08}, {0x65, 0x06}, {0x66, 0x40}, {0x67, 0x08},
    {0x68, 0x48}, {0x69, 0x0A}, {0x6A, 0x50}, {0x6B, 0x48},
    {0x6D, 0xC4}, {0x6E, 0x34}, {0x6F, 0x3C}, {0x70, 0x18}, {0x71, 0x20},
    {0x75, 0x50}, /* Finger Presence Detect */
    {0x1A, 0x03}, /* Ток ИК-светодиода 40 мА (вместо базовых 13 мА) */
};

static void a320_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct a320_data *data = CONTAINER_OF(dwork, struct a320_data, work);
    const struct a320_config *cfg = data->dev->config;
    uint8_t motion = 0;
    uint8_t xy[2] = {0};
    int16_t total_x = 0, total_y = 0;
    uint8_t reads = 0;

    /* Вычитываем накопленный буфер до сброса бита MOT (стр. 34 даташита) */
    while (reads < 8) {
        if (i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &motion) < 0) {
            break;
        }
        if (!(motion & 0x80)) {
            break;
        }

        /* Читаем Delta_X (0x03) и Delta_Y (0x04) за одну транзакцию с битом ai (0x83, стр. 29) */
        if (i2c_burst_read_dt(&cfg->i2c, A320_REG_DELTA_X | A320_I2C_AUTO_INC, xy, 2) == 0) {
            if (!(motion & 0x10)) { /* Если нет переполнения OVF */
                total_x += (int8_t)xy[0];
                total_y += (int8_t)xy[1];
            }
        }
        reads++;
    }

    if (total_x != 0 || total_y != 0) {
        data->idle_ticks = 0;
        if (total_x != 0) {
            input_report_rel(data->dev, INPUT_REL_X, total_x, (total_y == 0), K_FOREVER);
        }
        if (total_y != 0) {
            input_report_rel(data->dev, INPUT_REL_Y, total_y, true, K_FOREVER);
        }
    } else {
        data->idle_ticks++;
    }

    if (data->idle_ticks < 6 || gpio_pin_get_dt(&cfg->irq_gpio) > 0) {
        k_work_schedule(&data->work, K_MSEC(8));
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
    uint8_t dummy[2] = {0};

    if (!i2c_is_ready_dt(&cfg->i2c) || !gpio_is_ready_dt(&cfg->irq_gpio)) {
        return -ENODEV;
    }

    data->dev = dev;
    data->idle_ticks = 0;
    k_work_init_delayable(&data->work, a320_work_handler);

    /* 1. Обязательный аппаратный импульс NRST при старте (стр. 15 и 17 даташита) */
    if (gpio_is_ready_dt(&cfg->reset_gpio)) {
        gpio_pin_configure_dt(&cfg->reset_gpio, GPIO_OUTPUT_INACTIVE);
        k_msleep(100); /* tVRT-NRST = 100 мс */
        gpio_pin_set_dt(&cfg->reset_gpio, 1); /* NRST в активный LOW */
        k_msleep(5);   /* tNRST >= 20 мкс */
        gpio_pin_set_dt(&cfg->reset_gpio, 0); /* Отпускаем NRST в HIGH */
        k_msleep(30);  /* tMOT-RST = 23 мс */
    } else {
        i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_SOFT_RESET, 0x5A);
        k_msleep(100);
    }

    /* 2. Загружаем штатную таблицу инициализации OFN и яркости LED (40 мА) */
    for (size_t i = 0; i < ARRAY_SIZE(a320_init_regs); i++) {
        i2c_reg_write_byte_dt(&cfg->i2c, a320_init_regs[i][0], a320_init_regs[i][1]);
    }
    k_msleep(10);

    /* 3. Однократное чтение регистров движения после инициализации (п. 14, стр. 15) */
    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_MOTION, 0x00);
    i2c_burst_read_dt(&cfg->i2c, A320_REG_DELTA_X | A320_I2C_AUTO_INC, dummy, 2);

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
        .reset_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, reset_gpios, {0}),        \
    };                                                                         \
    DEVICE_DT_INST_DEFINE(inst, a320_init, NULL, &a320_data_##inst,            \
                          &a320_config_##inst, POST_KERNEL,                    \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(A320_DEFINE)
