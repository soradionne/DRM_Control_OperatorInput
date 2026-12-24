/*
 * i2c.c - shared I2C bus layer. See i2c.h for the rationale.
 */
#include "i2c.h"

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

static const char *TAG = "i2cbus";

/* ------------------------------------------------------------------ */
/* Internal helpers                                                    */
/* ------------------------------------------------------------------ */

/*
 * The IDF driver turns ms timeouts into ticks with pdMS_TO_TICKS(), which
 * rounds down. A timeout under one tick becomes 0 (fail at once), and a
 * 1-tick wait can expire almost immediately if the tick fires right after it
 * starts. So never use less than 2 ticks: 2 ms at 1000 Hz, 20 ms at 100 Hz.
 */
#define I2C_MIN_TIMEOUT_MS (2u * portTICK_PERIOD_MS)

static inline uint32_t clamp_timeout_ms(uint32_t ms)
{
    return ms < I2C_MIN_TIMEOUT_MS ? I2C_MIN_TIMEOUT_MS : ms;
}

#if CONFIG_FREERTOS_HZ < 1000
#warning "FreeRTOS tick is below 1000 Hz: I2C timeouts will be rounded up to 2 ticks"
#endif

static inline uint32_t lock_wait_ms(const i2cbus_t *bus)
{
    /* Long enough for another task's worst-case transfer incl. retries. */
    return bus->cfg.timeout_ms * (bus->cfg.retries + 1u) + 5u;
}

static inline bool is_bus_fault(esp_err_t err)
{
    /* NACK (INVALID_RESPONSE) = device said no; the bus itself is fine.
     * TIMEOUT / INVALID_STATE = controller or a slave is wedged -> recover. */
    return err == ESP_ERR_TIMEOUT || err == ESP_ERR_INVALID_STATE;
}

/*
 * Check the lines before handing them to the peripheral. A slave that was
 * mid-read when the MCU reset (brownout from the winch motor, for example)
 * can hold SDA low until it gets more SCL clocks. SCL stuck low means a short,
 * a missing pull-up or a slave that is stretching the clock forever: nothing
 * software can fix.
 */
static esp_err_t check_lines(const i2cbus_config_t *cfg, bool *sda_stuck)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << cfg->sda) | (1ULL << cfg->scl),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "gpio_config");
    esp_rom_delay_us(50);

    /* Allow up to ~10 ms of legitimate clock stretching. */
    int scl = gpio_get_level(cfg->scl);
    for (int i = 0; i < 100 && !scl; i++) {
        esp_rom_delay_us(100);
        scl = gpio_get_level(cfg->scl);
    }
    *sda_stuck = !gpio_get_level(cfg->sda);

    if (!scl) {
        ESP_LOGE(TAG, "SCL (GPIO%d) held low: check wiring/pull-ups", cfg->scl);
        return ESP_ERR_INVALID_STATE;
    }
    if (*sda_stuck) {
        ESP_LOGW(TAG, "SDA (GPIO%d) held low at init: will clock out stuck slave", cfg->sda);
    }
    return ESP_OK;
}

/* Caller holds the lock. */
static esp_err_t recover_locked(i2cbus_t *bus)
{
    bus->stats.bus_resets++;
    esp_err_t err = i2c_master_bus_reset(bus->handle); /* FSM reset + 9 clocks + STOP */
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bus reset failed: %s", esp_err_to_name(err));
    }
    return err;
}

/*
 * The single place every transfer goes through: lock, attempt, classify
 * error, recover, retry.
 */
static esp_err_t xfer(i2cdev_t *dev, const uint8_t *wr, size_t wlen, uint8_t *rd, size_t rlen)
{
    if (!dev || !dev->bus || !dev->handle || (!wlen && !rlen)) {
        return ESP_ERR_INVALID_ARG;
    }
    i2cbus_t *bus = dev->bus;

    if (xSemaphoreTakeRecursive(bus->lock, pdMS_TO_TICKS(lock_wait_ms(bus))) != pdTRUE) {
        bus->stats.lock_timeouts++; /* benign race on the counter is acceptable */
        dev->consecutive_fail++;
        return ESP_ERR_TIMEOUT;
    }

    const int tmo = (int)dev->timeout_ms;
    esp_err_t err = ESP_FAIL;

    for (uint32_t attempt = 0; attempt <= dev->retries; attempt++) {
        if (wlen && rlen) {
            err = i2c_master_transmit_receive(dev->handle, wr, wlen, rd, rlen, tmo);
        } else if (wlen) {
            err = i2c_master_transmit(dev->handle, wr, wlen, tmo);
        } else {
            err = i2c_master_receive(dev->handle, rd, rlen, tmo);
        }
        bus->stats.transfers++;

        if (err == ESP_OK) {
            break;
        }
        bus->stats.errors++;
        dev->errors++;

        if (err == ESP_ERR_INVALID_ARG) {
            break; /* retrying won't help */
        }
        if (err == ESP_ERR_INVALID_RESPONSE) {
            bus->stats.nacks++;
            /* AS5600 / MPU6050 can NACK briefly (e.g. during internal update); just retry. */
        } else if (is_bus_fault(err)) {
            bus->stats.timeouts++;
            recover_locked(bus);
        }
    }

    if (err == ESP_OK) {
        dev->consecutive_fail = 0;
    } else {
        dev->consecutive_fail++;
        /* Log the first failure of a streak and then every 100th, not every call. */
        if (dev->consecutive_fail == 1 || dev->consecutive_fail % 100 == 0) {
            ESP_LOGW(TAG, "%s@0x%02x: %s (x%lu)", dev->name ? dev->name : "dev", dev->addr,
                     esp_err_to_name(err), (unsigned long)dev->consecutive_fail);
        }
    }

    xSemaphoreGiveRecursive(bus->lock);
    return err;
}

/* ------------------------------------------------------------------ */
/* Bus                                                                 */
/* ------------------------------------------------------------------ */

esp_err_t i2cbus_init(i2cbus_t *bus, const i2cbus_config_t *cfg)
{
    ESP_RETURN_ON_FALSE(bus && cfg, ESP_ERR_INVALID_ARG, TAG, "null arg");
    memset(bus, 0, sizeof(*bus));
    bus->cfg = *cfg;
    if (bus->cfg.timeout_ms == 0) {
        bus->cfg.timeout_ms = 10;
    }
    bus->cfg.timeout_ms = clamp_timeout_ms(bus->cfg.timeout_ms);

    bool sda_stuck = false;
    ESP_RETURN_ON_ERROR(check_lines(cfg, &sda_stuck), TAG, "line check");

    bus->lock = xSemaphoreCreateRecursiveMutexStatic(&bus->lock_buf);

    i2c_master_bus_config_t bc = {
        .i2c_port = cfg->port,
        .sda_io_num = cfg->sda,
        .scl_io_num = cfg->scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = cfg->glitch_filter,
        .intr_priority = 0,
        .trans_queue_depth = 0, /* synchronous transfers only */
        .flags.enable_internal_pullup = cfg->internal_pullups,
    };
    esp_err_t err = i2c_new_master_bus(&bc, &bus->handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus: %s", esp_err_to_name(err));
        vSemaphoreDelete(bus->lock);
        bus->lock = NULL;
        return err;
    }

    /* Always clear once: cheap, and fixes the brownout-mid-read case. */
    recover_locked(bus);

    if (sda_stuck && !gpio_get_level(cfg->sda)) {
        ESP_LOGE(TAG, "SDA still low after bus clear");
        /* Continue anyway: device probes will report what's reachable. */
    }

    if (cfg->internal_pullups) {
        ESP_LOGW(TAG, "using internal pull-ups only: fine for bench, use external 2.2k-4.7k on the plane");
    }
    ESP_LOGI(TAG, "bus up: port %d SDA=%d SCL=%d", cfg->port, cfg->sda, cfg->scl);
    return ESP_OK;
}

esp_err_t i2cbus_deinit(i2cbus_t *bus)
{
    ESP_RETURN_ON_FALSE(bus && bus->handle, ESP_ERR_INVALID_STATE, TAG, "not initialised");
    esp_err_t err = i2c_del_master_bus(bus->handle); /* fails if devices remain */
    if (err == ESP_OK) {
        bus->handle = NULL;
        vSemaphoreDelete(bus->lock);
        bus->lock = NULL;
    }
    return err;
}

esp_err_t i2cbus_recover(i2cbus_t *bus)
{
    if (!i2cbus_lock(bus, lock_wait_ms(bus))) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = recover_locked(bus);
    i2cbus_unlock(bus);
    return err;
}

int i2cbus_scan(i2cbus_t *bus)
{
    if (!i2cbus_lock(bus, 100)) {
        return -1;
    }
    int found = 0;
    for (uint16_t a = 0x08; a <= 0x77; a++) {
        if (i2c_master_probe(bus->handle, a, (int)clamp_timeout_ms(5)) == ESP_OK) {
            ESP_LOGI(TAG, "  found 0x%02x", a);
            found++;
        }
    }
    i2cbus_unlock(bus);
    ESP_LOGI(TAG, "scan: %d device(s)", found);
    return found;
}

bool i2cbus_lock(i2cbus_t *bus, uint32_t timeout_ms)
{
    if (!bus || !bus->lock) {
        return false;
    }
    if (xSemaphoreTakeRecursive(bus->lock, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        bus->stats.lock_timeouts++;
        return false;
    }
    return true;
}

void i2cbus_unlock(i2cbus_t *bus)
{
    xSemaphoreGiveRecursive(bus->lock);
}

void i2cbus_get_stats(i2cbus_t *bus, i2cbus_stats_t *out)
{
    /* Counters are 32-bit (atomic loads on this target); a snapshot that's a
     * transfer or two stale is fine for telemetry, so don't block on the lock. */
    *out = bus->stats;
}

/* ------------------------------------------------------------------ */
/* Devices                                                             */
/* ------------------------------------------------------------------ */

esp_err_t i2cdev_add(i2cbus_t *bus, i2cdev_t *dev, const i2cdev_config_t *cfg)
{
    ESP_RETURN_ON_FALSE(bus && bus->handle && dev && cfg, ESP_ERR_INVALID_ARG, TAG, "null arg");
    memset(dev, 0, sizeof(*dev));
    dev->bus = bus;
    dev->addr = cfg->addr;
    dev->name = cfg->name;
    dev->timeout_ms = clamp_timeout_ms(cfg->timeout_ms ? cfg->timeout_ms : bus->cfg.timeout_ms);
    dev->retries = (cfg->retries == I2CDEV_RETRIES_DEFAULT) ? bus->cfg.retries : cfg->retries;

    if (!i2cbus_lock(bus, lock_wait_ms(bus))) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = i2c_master_probe(bus->handle, cfg->addr, (int)dev->timeout_ms);
    if (err != ESP_OK) {
        i2cbus_unlock(bus);
        ESP_LOGE(TAG, "%s@0x%02x not responding (%s)", cfg->name ? cfg->name : "dev", cfg->addr,
                 esp_err_to_name(err));
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = cfg->addr,
        .scl_speed_hz = cfg->speed_hz ? cfg->speed_hz : 400000,
        .scl_wait_us = 0, /* driver default clock-stretch timeout */
    };
    err = i2c_master_bus_add_device(bus->handle, &dc, &dev->handle);
    i2cbus_unlock(bus);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "%s@0x%02x added at %lu Hz", cfg->name ? cfg->name : "dev", cfg->addr,
                 (unsigned long)dc.scl_speed_hz);
    }
    return err;
}

esp_err_t i2cdev_remove(i2cdev_t *dev)
{
    ESP_RETURN_ON_FALSE(dev && dev->handle, ESP_ERR_INVALID_ARG, TAG, "null arg");
    if (!i2cbus_lock(dev->bus, lock_wait_ms(dev->bus))) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_bus_rm_device(dev->handle);
    if (err == ESP_OK) {
        dev->handle = NULL;
    }
    i2cbus_unlock(dev->bus);
    return err;
}

esp_err_t i2cdev_write(i2cdev_t *dev, const uint8_t *data, size_t len)
{
    return xfer(dev, data, len, NULL, 0);
}

esp_err_t i2cdev_read(i2cdev_t *dev, uint8_t *data, size_t len)
{
    return xfer(dev, NULL, 0, data, len);
}

esp_err_t i2cdev_write_read(i2cdev_t *dev, const uint8_t *wr, size_t wlen, uint8_t *rd, size_t rlen)
{
    return xfer(dev, wr, wlen, rd, rlen);
}

esp_err_t i2cdev_read_regs(i2cdev_t *dev, uint8_t reg, uint8_t *data, size_t len)
{
    return xfer(dev, &reg, 1, data, len);
}

esp_err_t i2cdev_write_regs(i2cdev_t *dev, uint8_t reg, const uint8_t *data, size_t len)
{
    if (len > I2CDEV_MAX_WRITE_LEN) {
        return ESP_ERR_INVALID_SIZE;
    }
    uint8_t buf[I2CDEV_MAX_WRITE_LEN + 1];
    buf[0] = reg;
    if (len) {
        memcpy(&buf[1], data, len);
    }
    return xfer(dev, buf, len + 1, NULL, 0);
}

esp_err_t i2cdev_read_u8(i2cdev_t *dev, uint8_t reg, uint8_t *val)
{
    return i2cdev_read_regs(dev, reg, val, 1);
}

esp_err_t i2cdev_write_u8(i2cdev_t *dev, uint8_t reg, uint8_t val)
{
    return i2cdev_write_regs(dev, reg, &val, 1);
}

esp_err_t i2cdev_read_u16_be(i2cdev_t *dev, uint8_t reg, uint16_t *val)
{
    uint8_t b[2];
    esp_err_t err = i2cdev_read_regs(dev, reg, b, 2);
    if (err == ESP_OK) {
        *val = (uint16_t)((b[0] << 8) | b[1]);
    }
    return err;
}

esp_err_t i2cdev_write_u16_be(i2cdev_t *dev, uint8_t reg, uint16_t val)
{
    uint8_t b[2] = {(uint8_t)(val >> 8), (uint8_t)val};
    return i2cdev_write_regs(dev, reg, b, 2);
}

esp_err_t i2cdev_update_bits_u8(i2cdev_t *dev, uint8_t reg, uint8_t mask, uint8_t val)
{
    if (!i2cbus_lock(dev->bus, lock_wait_ms(dev->bus))) {
        return ESP_ERR_TIMEOUT;
    }
    uint8_t cur;
    esp_err_t err = i2cdev_read_u8(dev, reg, &cur);
    if (err == ESP_OK) {
        uint8_t nv = (uint8_t)((cur & ~mask) | (val & mask));
        if (nv != cur) {
            err = i2cdev_write_u8(dev, reg, nv);
        }
    }
    i2cbus_unlock(dev->bus);
    return err;
}

esp_err_t i2cdev_update_bits_u16_be(i2cdev_t *dev, uint8_t reg, uint16_t mask, uint16_t val)
{
    if (!i2cbus_lock(dev->bus, lock_wait_ms(dev->bus))) {
        return ESP_ERR_TIMEOUT;
    }
    uint16_t cur;
    esp_err_t err = i2cdev_read_u16_be(dev, reg, &cur);
    if (err == ESP_OK) {
        uint16_t nv = (uint16_t)((cur & ~mask) | (val & mask));
        if (nv != cur) {
            err = i2cdev_write_u16_be(dev, reg, nv);
        }
    }
    i2cbus_unlock(dev->bus);
    return err;
}
