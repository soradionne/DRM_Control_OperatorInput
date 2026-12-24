/*
 * i2c.h - shared I2C bus layer on top of the ESP-IDF i2c_master driver.
 *
 * Purpose: one place to deal with bus-level quirks so device drivers
 * (AS5600, INA226, MPU6050, ...) only think in registers.
 *
 *  - Stuck-bus recovery at init (slave holding SDA low after a brownout/reset
 *    mid-transfer) and at runtime after timeouts.
 *  - Bounded retries with per-device retry/timeout policy (a 1 kHz encoder
 *    read wants 0 retries and a short timeout; a config write wants retries).
 *  - A recursive bus mutex (with priority inheritance) so multi-transaction
 *    sequences (read-modify-write, multi-register setup) are atomic with
 *    respect to other tasks using other devices on the same bus.
 *  - Error statistics for bus health monitoring / telemetry.
 *
 * Naming note: IDF already defines `i2c_dev_t` (register struct) and
 * `i2c_bus_t`-style private types, so this layer uses i2cbus_ / i2cdev_.
 *
 * All functions must be called from task context (not ISR).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Pass as i2cdev_config_t.retries to inherit the bus default. */
#define I2CDEV_RETRIES_DEFAULT 0xFF

/* Largest payload accepted by i2cdev_write_regs() (register byte excluded). */
#define I2CDEV_MAX_WRITE_LEN 32

typedef struct {
    i2c_port_num_t port;        /* I2C_NUM_0, or -1 for auto */
    gpio_num_t sda;
    gpio_num_t scl;
    bool internal_pullups;      /* ~45k: OK for bring-up only. Use 2.2k-4.7k external. */
    uint8_t glitch_filter;      /* in I2C module clock cycles; 7 is the IDF-typical value */
    uint32_t timeout_ms;        /* default per-transfer timeout */
    uint8_t retries;            /* default extra attempts after a failure */
} i2cbus_config_t;

/* Sensible defaults; override pins (and anything else) after copying. */
#define I2CBUS_CONFIG_DEFAULT(_sda, _scl) \
    { .port = I2C_NUM_0, .sda = (_sda), .scl = (_scl), .internal_pullups = false, \
      .glitch_filter = 7, .timeout_ms = 10, .retries = 2 }

typedef struct {
    uint32_t transfers;     /* attempts, including retries */
    uint32_t errors;        /* failed attempts */
    uint32_t nacks;         /* ESP_ERR_INVALID_RESPONSE (device absent/busy) */
    uint32_t timeouts;      /* ESP_ERR_TIMEOUT / ESP_ERR_INVALID_STATE (bus problem) */
    uint32_t bus_resets;    /* recoveries performed */
    uint32_t lock_timeouts; /* gave up waiting for another task's transfer */
} i2cbus_stats_t;

typedef struct {
    i2c_master_bus_handle_t handle;
    SemaphoreHandle_t lock;
    StaticSemaphore_t lock_buf;
    i2cbus_config_t cfg;
    i2cbus_stats_t stats;
} i2cbus_t;

typedef struct {
    uint16_t addr;          /* 7-bit address */
    uint32_t speed_hz;      /* SCL for this device, e.g. 400000 */
    uint32_t timeout_ms;    /* 0 = bus default */
    uint8_t retries;        /* I2CDEV_RETRIES_DEFAULT = bus default */
    const char *name;       /* for logs, may be NULL */
} i2cdev_config_t;

typedef struct {
    i2cbus_t *bus;
    i2c_master_dev_handle_t handle;
    uint16_t addr;
    uint32_t timeout_ms;
    uint8_t retries;
    const char *name;
    uint32_t errors;            /* lifetime failed attempts on this device */
    uint32_t consecutive_fail;  /* failed calls in a row (reset on success) */
} i2cdev_t;

/* ---------------- Bus ---------------- */

/* Checks line levels, creates the bus and clears it (9 SCL clocks + STOP). */
esp_err_t i2cbus_init(i2cbus_t *bus, const i2cbus_config_t *cfg);
esp_err_t i2cbus_deinit(i2cbus_t *bus);

/* Reset the controller FSM and clock out a stuck slave. Takes the bus lock. */
esp_err_t i2cbus_recover(i2cbus_t *bus);

/* Log every address that ACKs. Debug helper. Returns number found. */
int i2cbus_scan(i2cbus_t *bus);

/* Hold the bus across several transfers (recursive; device calls nest inside). */
bool i2cbus_lock(i2cbus_t *bus, uint32_t timeout_ms);
void i2cbus_unlock(i2cbus_t *bus);

void i2cbus_get_stats(i2cbus_t *bus, i2cbus_stats_t *out);

/* ---------------- Devices ---------------- */

/* Adds and probes the device. ESP_ERR_NOT_FOUND if it doesn't ACK (not added). */
esp_err_t i2cdev_add(i2cbus_t *bus, i2cdev_t *dev, const i2cdev_config_t *cfg);
esp_err_t i2cdev_remove(i2cdev_t *dev);

/* Raw transfers (with retry/recovery policy). */
esp_err_t i2cdev_write(i2cdev_t *dev, const uint8_t *data, size_t len);
esp_err_t i2cdev_read(i2cdev_t *dev, uint8_t *data, size_t len);
esp_err_t i2cdev_write_read(i2cdev_t *dev, const uint8_t *wr, size_t wlen, uint8_t *rd, size_t rlen);

/* 8-bit register address helpers (repeated-start read, auto-increment burst). */
esp_err_t i2cdev_read_regs(i2cdev_t *dev, uint8_t reg, uint8_t *data, size_t len);
esp_err_t i2cdev_write_regs(i2cdev_t *dev, uint8_t reg, const uint8_t *data, size_t len);

esp_err_t i2cdev_read_u8(i2cdev_t *dev, uint8_t reg, uint8_t *val);
esp_err_t i2cdev_write_u8(i2cdev_t *dev, uint8_t reg, uint8_t val);
esp_err_t i2cdev_read_u16_be(i2cdev_t *dev, uint8_t reg, uint16_t *val);
esp_err_t i2cdev_write_u16_be(i2cdev_t *dev, uint8_t reg, uint16_t val);

/* Atomic read-modify-write: reg = (reg & ~mask) | (val & mask). */
esp_err_t i2cdev_update_bits_u8(i2cdev_t *dev, uint8_t reg, uint8_t mask, uint8_t val);
esp_err_t i2cdev_update_bits_u16_be(i2cdev_t *dev, uint8_t reg, uint16_t mask, uint16_t val);

#ifdef __cplusplus
}
#endif
