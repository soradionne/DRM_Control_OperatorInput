/*
 * as5600.h - AS5600 12-bit magnetic angle sensor, with multi-turn tracking.
 *
 * The AS5600 only knows the angle within one revolution (0..4095). This
 * driver turns that into an unbounded signed count by unwrapping every
 * sample: as long as the shaft turns less than half a revolution between
 * two successful samples, no turns are lost.
 *
 *   Sample-rate rule:  f_sample > 2 * rev_per_s   (aim for 4x or more)
 *   5/16" pulley, ~25 mm circumference, 5 m/s line -> 200 rev/s -> >= 1 kHz.
 *
 * Call as5600_update() at a fixed rate from one high-priority task.
 * as5600_get_count() / as5600_get_state() are safe to call from any task.
 *
 * This driver deals in counts only. mm-per-count, homing logic and line
 * length belong in the spool layer above it.
 *
 * Never writes the OTP BURN register: all configuration is volatile and
 * re-applied at every init.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AS5600_I2C_ADDR       0x36
#define AS5600_COUNTS_PER_REV 4096

/* Registers */
#define AS5600_REG_ZMCO       0x00
#define AS5600_REG_ZPOS       0x01 /* 0x01-0x02 */
#define AS5600_REG_MPOS       0x03 /* 0x03-0x04 */
#define AS5600_REG_MANG       0x05 /* 0x05-0x06 */
#define AS5600_REG_CONF       0x07 /* 0x07-0x08 */
#define AS5600_REG_STATUS     0x0B
#define AS5600_REG_RAW_ANGLE  0x0C /* 0x0C-0x0D */
#define AS5600_REG_ANGLE      0x0E /* 0x0E-0x0F, scaled by ZPOS/MPOS: not used */
#define AS5600_REG_AGC        0x1A
#define AS5600_REG_MAGNITUDE  0x1B /* 0x1B-0x1C */

/* STATUS bits */
#define AS5600_STATUS_MH      (1u << 3) /* magnet too strong (AGC at minimum) */
#define AS5600_STATUS_ML      (1u << 4) /* magnet too weak (AGC at maximum) */
#define AS5600_STATUS_MD      (1u << 5) /* magnet detected */

/* CONF fields (16-bit register, high byte at 0x07) */
typedef enum {
    AS5600_SF_16X = 0, /* step response ~2.2 ms, lowest noise */
    AS5600_SF_8X = 1,  /* ~1.1 ms */
    AS5600_SF_4X = 2,  /* ~0.55 ms */
    AS5600_SF_2X = 3,  /* ~0.29 ms, fastest */
} as5600_slow_filter_t;

/* Fast-filter threshold. The odd ordering is the datasheet's. */
typedef enum {
    AS5600_FTH_SLOW_ONLY = 0,
    AS5600_FTH_6LSB = 1,
    AS5600_FTH_7LSB = 2,
    AS5600_FTH_9LSB = 3,
    AS5600_FTH_18LSB = 4,
    AS5600_FTH_21LSB = 5,
    AS5600_FTH_24LSB = 6,
    AS5600_FTH_10LSB = 7,
} as5600_fast_thresh_t;

typedef enum {
    AS5600_HYST_OFF = 0,
    AS5600_HYST_1LSB = 1,
    AS5600_HYST_2LSB = 2,
    AS5600_HYST_3LSB = 3,
} as5600_hyst_t;

typedef struct {
    uint32_t speed_hz;                /* 400 kHz safe; the AS5600 supports 1 MHz (FM+) */
    uint32_t timeout_ms;              /* per transfer */
    uint8_t retries;                  /* per transfer; keep low, update() runs at kHz rates */
    as5600_slow_filter_t slow_filter;
    as5600_fast_thresh_t fast_thresh;
    as5600_hyst_t hysteresis;         /* OFF: hysteresis is a dead band on direction reversal */
    bool invert;                      /* flip count direction (or tie the DIR pin) */

    /*
     * Tracking is declared lost if no good sample arrives within this window,
     * because the shaft may have turned more than half a revolution unseen.
     * Set it to the time for half a rev at max speed:
     *   gap_us = 0.5 * circumference_mm / max_speed_mm_per_s * 1e6
     *   (25 mm, 5000 mm/s -> 2500 us). 0 disables the check.
     */
    uint32_t max_gap_us;

    /* |delta| per sample above this counts as an overspeed warning
     * (default 1/4 rev). Above AS5600_DELTA_LIMIT tracking is declared lost. */
    uint16_t overspeed_delta;
} as5600_config_t;

/* Unwrap is ambiguous at 2048 (half a rev). Past 0.45 rev, treat it as lost. */
#define AS5600_DELTA_LIMIT 1843

#define AS5600_CONFIG_DEFAULT()                                              \
    {                                                                        \
        .speed_hz = 400000, .timeout_ms = 3, .retries = 1,                   \
        .slow_filter = AS5600_SF_2X, .fast_thresh = AS5600_FTH_SLOW_ONLY,    \
        .hysteresis = AS5600_HYST_OFF, .invert = false, .max_gap_us = 2500,  \
        .overspeed_delta = 1024,                                             \
    }

typedef struct {
    int64_t count;            /* accumulated counts since last zero/set */
    int64_t sample_time_us;   /* esp_timer time of the last good sample */
    uint16_t raw;             /* last raw angle 0..4095 */
    int16_t last_delta;       /* counts moved in the last sample interval */
    uint8_t status;           /* last STATUS byte */
    bool valid;               /* count continuous since last zero (false => re-home) */
    uint32_t samples;         /* good samples */
    uint32_t read_errors;     /* failed update() reads */
    uint32_t magnet_faults;   /* samples with MD clear */
    uint32_t overspeed_events;
    uint32_t sync_losses;     /* times 'valid' went true -> false */
} as5600_state_t;

typedef struct {
    uint8_t status;
    uint8_t agc;              /* mid-range is ideal: 0..255 at 5 V, 0..128 at 3.3 V */
    uint16_t magnitude;
    uint16_t raw;
    uint8_t zmco;             /* number of OTP burns done (0 = factory) */
    uint16_t conf;
} as5600_diag_t;

typedef struct {
    i2cdev_t dev;
    as5600_config_t cfg;
    portMUX_TYPE mux;
    as5600_state_t st;
    bool primed;              /* have a reference raw value to diff against */
} as5600_t;

/*
 * Add the device, apply CONF (volatile), verify, check the magnet, take the
 * first reference sample and zero the count.
 * Returns ESP_ERR_NOT_FOUND if it doesn't ACK, or ESP_ERR_INVALID_STATE if
 * there's no magnet. In the second case the device stays added and update()
 * starts tracking once the magnet shows up (valid stays false).
 */
esp_err_t as5600_init(as5600_t *s, i2cbus_t *bus, const as5600_config_t *cfg);

/*
 * Read STATUS and RAW ANGLE in one burst and advance the multi-turn count.
 * Call at a fixed rate (1-2 kHz) from a single task.
 */
esp_err_t as5600_update(as5600_t *s);

/* Thread-safe accessors. get_count returns 'valid'. */
bool as5600_get_count(as5600_t *s, int64_t *count);
void as5600_get_state(as5600_t *s, as5600_state_t *out);

/* Set the count (e.g. 0 at the home switch). Marks tracking valid if the magnet is OK. */
void as5600_set_count(as5600_t *s, int64_t count);

/* Slow, for bring-up and magnet placement. Don't call from the update task's hot path. */
esp_err_t as5600_read_diag(as5600_t *s, as5600_diag_t *out);

/* Re-apply CONF, for example to change filter settings at runtime. */
esp_err_t as5600_apply_conf(as5600_t *s);

static inline float as5600_raw_to_deg(uint16_t raw)
{
    return (float)raw * (360.0f / AS5600_COUNTS_PER_REV);
}

#ifdef __cplusplus
}
#endif
