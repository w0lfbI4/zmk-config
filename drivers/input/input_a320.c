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
#define A320_REG_DELTA_Y        0x04
#define A320_REG_SQUAL          0x05
#define A320_REG_LED_CONTROL    0x1A
#define A320_REG_SOFT_RESET     0x3A

#define A320_MIN_SQUAL          22
#define A320_MOTION_DIVISOR     3
#define A320_MAX_DELTA          32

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
    uint32_t last_motion_ms;
    uint32_t last_verify_ms;
    uint32_t last_identity_ms;
    int32_t remainder_x;
    int32_t remainder_y;
};
static const uint8_t a320_init_regs[][2] = {
    {0x60, 0xB4}, /* Enable XY quantization; keep other OFN settings unchanged */
    {0x62, 0x12}, /* Recommended wake resolution and 500 CPI setting */
    {0x73, 0x99}, /* Datasheet reset-default XY quantization control */
    {0x74, 0x02}, /* Datasheet reset-default XY quantization threshold */
    {0x63, 0x0E}, /* Recommended speed-switching configuration */
    {0x64, 0x08}, {0x65, 0x06}, {0x66, 0x40}, {0x67, 0x08},
    {0x68, 0x48}, {0x69, 0x0A}, {0x6A, 0x50}, {0x6B, 0x48},
    {0x6D, 0xC4}, {0x6E, 0x34}, {0x6F, 0x3C}, {0x70, 0x18}, {0x71, 0x20},
    {0x75, 0x50}, /* Finger Presence Detect */
    {0x1A, 0x01}, /* Keep the existing LED setting unchanged */
};

static const uint8_t a320_verify_regs[][2] = {
    {0x60, 0xB4},
    {0x62, 0x12},
    {0x63, 0x0E},
    {0x73, 0x99},
    {0x74, 0x02},
};

#define A320_MAX_DRAIN_READS      8
#define A320_IDENTITY_INTERVAL_MS 5000U

/*
 * nice!nano v2 Pro Micro I2C pins:
 * SDA = P0.17, SCL = P0.20.
 * Sample the MCU side of the level shifter when an I2C transaction fails.
 */
static void a320_log_i2c_lines(void)
{
    const struct device *gpio0 = DEVICE_DT_GET(DT_NODELABEL(gpio0));

    if (!device_is_ready(gpio0)) {
        LOG_ERR("I2C line state unavailable: GPIO0 not ready");
        return;
    }

    int sda = gpio_pin_get_raw(gpio0, 17);
    int scl = gpio_pin_get_raw(gpio0, 20);

    LOG_ERR("I2C lines at MCU: SDA(P0.17)=%d SCL(P0.20)=%d (0=LOW, 1=HIGH)",
            sda, scl);
}

/*
 * Read the four A320 identification registers. These reads are non-destructive
 * and do not alter sensor configuration or motion data.
 */
static void a320_read_identity(const struct a320_config *cfg, const char *stage)
{
    static const struct {
        uint8_t reg;
        uint8_t expected;
        const char *name;
    } ids[] = {
        {0x00, 0x83, "Product_ID"},
        {0x01, 0x01, "Revision_ID"},
        {0x3E, 0xFE, "Inverse_Revision_ID"},
        {0x3F, 0x7C, "Inverse_Product_ID"},
    };
    bool all_match = true;
    bool read_error = false;

    LOG_INF("A320 identity check (%s):", stage);

    for (size_t i = 0; i < ARRAY_SIZE(ids); i++) {
        uint8_t value = 0;
        int ret = i2c_reg_read_byte_dt(&cfg->i2c, ids[i].reg, &value);

        if (ret < 0) {
            read_error = true;
            all_match = false;
            LOG_WRN("Identity read failed: %s reg 0x%02X, error %d",
                    ids[i].name, ids[i].reg, ret);
        } else {
            bool match = value == ids[i].expected;
            if (!match) {
                all_match = false;
            }
            LOG_INF("Identity %s reg 0x%02X: got 0x%02X, expected 0x%02X (%s)",
                    ids[i].name, ids[i].reg, value, ids[i].expected,
                    match ? "MATCH" : "MISMATCH");
        }
    }

    if (read_error) {
        LOG_WRN("A320 ID READ ERROR (%s)", stage);
    } else if (all_match) {
        LOG_INF("A320 ID MATCH (%s)", stage);
    } else {
        LOG_WRN("A320 ID MISMATCH (%s)", stage);
    }
}

static void a320_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct a320_data *data = CONTAINER_OF(dwork, struct a320_data, work);
    const struct a320_config *cfg = data->dev->config;
    uint8_t motion = 0, raw_x = 0, raw_y = 0, squal = 0;
    int ret;
    int reads;
    bool drain_limit_reached = false;
    uint32_t verify_now = k_uptime_get_32();

    /* Repeat identity reads every 5 seconds so logs can be captured after boot. */
    if ((uint32_t)(verify_now - data->last_identity_ms) >=
        A320_IDENTITY_INTERVAL_MS) {
        data->last_identity_ms = verify_now;
        a320_read_identity(cfg, "periodic");
    }

    /* Read back the three configuration registers every 30 seconds. */
    if ((uint32_t)(verify_now - data->last_verify_ms) >= 30000U) {
        data->last_verify_ms = verify_now;

        for (size_t i = 0; i < ARRAY_SIZE(a320_verify_regs); i++) {
            uint8_t value = 0;
            uint8_t reg = a320_verify_regs[i][0];
            uint8_t expected = a320_verify_regs[i][1];
            int verify_ret = i2c_reg_read_byte_dt(&cfg->i2c, reg, &value);

            if (verify_ret < 0) {
                LOG_WRN("Periodic config read failed: reg 0x%02X, error %d",
                        reg, verify_ret);
            } else {
                LOG_INF("Periodic config: reg 0x%02X expected 0x%02X, got 0x%02X (%s)",
                        reg, expected, value,
                        value == expected ? "MATCH" : "MISMATCH");
            }
        }
    }

    /*
     * A320 can retain motion in its internal counters. Drain each reported
     * sample and re-read MOTION until MOT clears, but bound the work duration.
     */
    for (reads = 0; reads < A320_MAX_DRAIN_READS; reads++) {
        ret = i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_MOTION, &motion);
        if (ret < 0) {
            LOG_ERR("I2C read failed: reg 0x%02X (MOTION), error %d",
                    A320_REG_MOTION, ret);
            a320_log_i2c_lines();
            data->idle_ticks++;
            break;
        }

        if (!(motion & 0x80)) {
            data->idle_ticks++;
            break;
        }

        if (motion & 0x10) {
            LOG_WRN("MOTION OVF set (MOTION=0x%02X); draining deltas without clearing register",
                    motion);
        }

        /* Read X then Y as required by the A320 motion-data sequence. */
        ret = i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, &raw_x);
        if (ret < 0) {
            LOG_ERR("I2C read failed: reg 0x%02X (DELTA_X), error %d",
                    A320_REG_DELTA_X, ret);
            a320_log_i2c_lines();
            data->idle_ticks++;
            break;
        }

        ret = i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, &raw_y);
        if (ret < 0) {
            LOG_ERR("I2C read failed: reg 0x%02X (DELTA_Y), error %d",
                    A320_REG_DELTA_Y, ret);
            a320_log_i2c_lines();
            data->idle_ticks++;
            break;
        }

        ret = i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_SQUAL, &squal);
        if (ret < 0) {
            LOG_ERR("I2C read failed: reg 0x%02X (SQUAL), error %d",
                    A320_REG_SQUAL, ret);
            a320_log_i2c_lines();
            data->idle_ticks++;
            continue;
        }

        int8_t dx = (int8_t)raw_x;
        int8_t dy = (int8_t)raw_y;
        uint32_t now = k_uptime_get_32();
        uint32_t dt = data->last_motion_ms
                          ? now - data->last_motion_ms
                          : 0;

        data->last_motion_ms = now;

        LOG_INF("MOT: %02X | DX: %d | DY: %d | SQUAL: %u | DT: %u ms",
                motion, dx, dy, squal, dt);

        if ((dx != 0 || dy != 0) && squal >= A320_MIN_SQUAL) {
            data->idle_ticks = 0;

            /*
             * Limit unusually large per-sample deltas so accumulated bursts
             * cannot produce abrupt cursor jumps. Raw values remain in the
             * diagnostic log above.
             */
            int32_t filtered_x = dx;
            int32_t filtered_y = dy;

            if (filtered_x > A320_MAX_DELTA) {
                filtered_x = A320_MAX_DELTA;
            } else if (filtered_x < -A320_MAX_DELTA) {
                filtered_x = -A320_MAX_DELTA;
            }

            if (filtered_y > A320_MAX_DELTA) {
                filtered_y = A320_MAX_DELTA;
            } else if (filtered_y < -A320_MAX_DELTA) {
                filtered_y = -A320_MAX_DELTA;
            }

            data->remainder_x += filtered_x;
            data->remainder_y += filtered_y;

            int32_t out_x = data->remainder_x / A320_MOTION_DIVISOR;
            int32_t out_y = data->remainder_y / A320_MOTION_DIVISOR;

            data->remainder_x -= out_x * A320_MOTION_DIVISOR;
            data->remainder_y -= out_y * A320_MOTION_DIVISOR;

            if (out_x != 0) {
                input_report_rel(data->dev, INPUT_REL_X, out_x,
                                 (out_y == 0), K_FOREVER);
            }

            if (out_y != 0) {
                input_report_rel(data->dev, INPUT_REL_Y, out_y,
                                 true, K_FOREVER);
            }
        } else {
            data->idle_ticks++;
        }

        if (reads == A320_MAX_DRAIN_READS - 1) {
            drain_limit_reached = true;
        }
    }

    /*
     * Diagnostic mode: keep polling even after several empty reads.
     * This distinguishes a missed IRQ from the sensor stopping its reports.
     */
    int irq_state = gpio_pin_get_dt(&cfg->irq_gpio);
    LOG_DBG("Poll status: IRQ=%d, idle_ticks=%u, drain_limit=%d",
            irq_state, data->idle_ticks, drain_limit_reached);

    if (drain_limit_reached) {
        /* More motion may remain; continue draining in a fresh work item. */
        data->idle_ticks = 0;
        k_work_schedule(&data->work, K_NO_WAIT);
    } else {
        /* Do not rely on IRQ to restart polling during this diagnostic test. */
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
    uint8_t dummy = 0;

    if (!i2c_is_ready_dt(&cfg->i2c) || !gpio_is_ready_dt(&cfg->irq_gpio)) {
        return -ENODEV;
    }

    data->dev = dev;
    data->idle_ticks = 0;
    data->last_verify_ms = k_uptime_get_32();
    data->last_identity_ms = k_uptime_get_32();
    k_work_init_delayable(&data->work, a320_work_handler);

    if (gpio_is_ready_dt(&cfg->reset_gpio)) {
        gpio_pin_configure_dt(&cfg->reset_gpio, GPIO_OUTPUT_INACTIVE);
        k_msleep(100);
        gpio_pin_set_dt(&cfg->reset_gpio, 1);
        k_msleep(5);
        gpio_pin_set_dt(&cfg->reset_gpio, 0);
        k_msleep(30);
    } else {
        i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_SOFT_RESET, 0x5A);
        k_msleep(100);
    }


    for (size_t i = 0; i < ARRAY_SIZE(a320_init_regs); i++) {
        i2c_reg_write_byte_dt(&cfg->i2c, a320_init_regs[i][0], a320_init_regs[i][1]);
    }
    k_msleep(10);

    /* Verify the key OFN configuration registers without changing LED drive. */
    for (size_t i = 0; i < ARRAY_SIZE(a320_verify_regs); i++) {
        uint8_t value = 0;
        int ret = i2c_reg_read_byte_dt(&cfg->i2c, a320_verify_regs[i][0], &value);

        if (ret < 0) {
            LOG_WRN("Config readback failed: reg 0x%02X, error %d",
                    a320_verify_regs[i][0], ret);
        } else if (value != a320_verify_regs[i][1]) {
            LOG_WRN("Config mismatch: reg 0x%02X expected 0x%02X, got 0x%02X",
                    a320_verify_regs[i][0], a320_verify_regs[i][1], value);
        } else {
            LOG_INF("Config verified: reg 0x%02X = 0x%02X",
                    a320_verify_regs[i][0], value);
        }
    }

    i2c_reg_write_byte_dt(&cfg->i2c, A320_REG_MOTION, 0x00);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_X, &dummy);
    i2c_reg_read_byte_dt(&cfg->i2c, A320_REG_DELTA_Y, &dummy);

    gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
    gpio_init_callback(&data->irq_cb, a320_irq_callback, BIT(cfg->irq_gpio.pin));
    gpio_add_callback(cfg->irq_gpio.port, &data->irq_cb);
    gpio_pin_interrupt_configure_dt(&cfg->irq_gpio, GPIO_INT_EDGE_TO_ACTIVE);

    /* Start delayed polling unconditionally; identity is checked every 5 s. */
    k_work_schedule(&data->work, K_MSEC(A320_IDENTITY_INTERVAL_MS));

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
