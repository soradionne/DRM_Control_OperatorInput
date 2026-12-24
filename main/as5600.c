/*
 * as5600.c - AS5600 driver with multi-turn unwrap. See as5600.h.
 */
#include "as5600.h"

#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "as5600";

/* CONF layout (16 bits, MSB first over the wire):
 *  13 WD | 12:10 FTH | 9:8 SF | 7:6 PWMF | 5:4 OUTS | 3:2 HYST | 1:0 PM
 * Bits 15:14 are reserved and preserved. */
#define CONF_MASK 0x3FFFu

static uint16_t build_conf(const as5600_config_t *c)
{
    uint16_t v = 0;
    v |= (0u & 0x3u) << 0;                     /* PM = NOM: always-on, full rate */
    v |= ((uint16_t)c->hysteresis & 0x3u) << 2;
    v |= (0u & 0x3u) << 4;                     /* OUTS = analog (OUT pin unused) */
    v |= (0u & 0x3u) << 6;                     /* PWMF: n/a */
    v |= ((uint16_t)c->slow_filter & 0x3u) << 8;
    v |= ((uint16_t)c->fast_thresh & 0x7u) << 10;
    v |= (0u) << 13;                           /* WD off: it drops to LPM3 (slow polling) after 1 min still */
    return v;
}

esp_err_t as5600_apply_conf(as5600_t *s)
{
    const uint16_t want = build_conf(&s->cfg);
    ESP_RETURN_ON_ERROR(i2cdev_update_bits_u16_be(&s->dev, AS5600_REG_CONF, CONF_MASK, want), TAG,
                        "CONF write");

    uint16_t got = 0;
    ESP_RETURN_ON_ERROR(i2cdev_read_u16_be(&s->dev, AS5600_REG_CONF, &got), TAG, "CONF read");
    if ((got & CONF_MASK) != want) {
        ESP_LOGE(TAG, "CONF verify failed: wrote 0x%04x read 0x%04x", want, got);
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

static inline uint16_t decode_raw(const uint8_t *b)
{
    return (uint16_t)(((b[0] & 0x0Fu) << 8) | b[1]);
}

/* Caller holds s->mux. */
static inline void lose_sync_locked(as5600_t *s)
{
    if (s->st.valid) {
        s->st.valid = false;
        s->st.sync_losses++;
    }
}

esp_err_t as5600_init(as5600_t *s, i2cbus_t *bus, const as5600_config_t *cfg)
{
    ESP_RETURN_ON_FALSE(s && bus && cfg, ESP_ERR_INVALID_ARG, TAG, "null arg");
    memset(s, 0, sizeof(*s));
    s->cfg = *cfg;
    portMUX_INITIALIZE(&s->mux);

    const i2cdev_config_t dc = {
        .addr = AS5600_I2C_ADDR,
        .speed_hz = cfg->speed_hz,
        .timeout_ms = cfg->timeout_ms,
        .retries = cfg->retries,
        .name = "as5600",
    };
    ESP_RETURN_ON_ERROR(i2cdev_add(bus, &s->dev, &dc), TAG, "add");

    ESP_RETURN_ON_ERROR(as5600_apply_conf(s), TAG, "conf");

    as5600_diag_t d;
    ESP_RETURN_ON_ERROR(as5600_read_diag(s, &d), TAG, "diag");
    ESP_LOGI(TAG, "status=0x%02x agc=%u mag=%u raw=%u zmco=%u conf=0x%04x", d.status, d.agc,
             d.magnitude, d.raw, d.zmco, d.conf);
    if (d.zmco) {
        ESP_LOGW(TAG, "ZPOS/MPOS were burned %u time(s); harmless here (RAW ANGLE is used)", d.zmco);
    }

    if (!(d.status & AS5600_STATUS_MD)) {
        ESP_LOGE(TAG, "no magnet detected");
        return ESP_ERR_INVALID_STATE;
    }
    if (d.status & AS5600_STATUS_ML) {
        ESP_LOGW(TAG, "magnet too weak / too far (AGC=%u)", d.agc);
    }
    if (d.status & AS5600_STATUS_MH) {
        ESP_LOGW(TAG, "magnet too strong / too close (AGC=%u)", d.agc);
    }

    /* Prime: this sample becomes the reference and the count starts at 0. */
    taskENTER_CRITICAL(&s->mux);
    s->st.raw = d.raw;
    s->st.status = d.status;
    s->st.count = 0;
    s->st.sample_time_us = esp_timer_get_time();
    s->st.valid = true;
    s->primed = true;
    taskEXIT_CRITICAL(&s->mux);
    return ESP_OK;
}

esp_err_t as5600_update(as5600_t *s)
{
    /* STATUS (0x0B) is directly before RAW ANGLE (0x0C-0x0D): one burst gives
     * both, so magnet health is checked on every sample at no extra cost. */
    uint8_t b[3];
    esp_err_t err = i2cdev_read_regs(&s->dev, AS5600_REG_STATUS, b, sizeof(b));
    const int64_t now = esp_timer_get_time();

    taskENTER_CRITICAL(&s->mux);

    if (err != ESP_OK) {
        s->st.read_errors++;
        if (s->primed && s->cfg.max_gap_us && (now - s->st.sample_time_us) > (int64_t)s->cfg.max_gap_us) {
            lose_sync_locked(s);
            s->primed = false; /* re-reference on the next good sample */
        }
        taskEXIT_CRITICAL(&s->mux);
        return err;
    }

    const uint8_t status = b[0];
    const uint16_t raw = decode_raw(&b[1]);
    s->st.status = status;

    if (!(status & AS5600_STATUS_MD)) {
        /* Angle is meaningless without a magnet: the count can't be trusted any more. */
        s->st.magnet_faults++;
        lose_sync_locked(s);
        s->primed = false;
        taskEXIT_CRITICAL(&s->mux);
        return ESP_ERR_INVALID_STATE;
    }

    if (!s->primed) {
        /* Recovering after a gap or a magnet fault: re-reference, keep valid=false
         * until the owner re-homes with as5600_set_count(). */
        s->st.raw = raw;
        s->st.last_delta = 0;
        s->st.sample_time_us = now;
        s->primed = true;
        taskEXIT_CRITICAL(&s->mux);
        return ESP_OK;
    }

    if (s->cfg.max_gap_us && (now - s->st.sample_time_us) > (int64_t)s->cfg.max_gap_us) {
        /* Too long since the last good sample: revolutions may have been missed. */
        lose_sync_locked(s);
    }

    int32_t delta = (int32_t)raw - (int32_t)s->st.raw;
    if (delta > AS5600_COUNTS_PER_REV / 2) {
        delta -= AS5600_COUNTS_PER_REV;
    } else if (delta < -AS5600_COUNTS_PER_REV / 2) {
        delta += AS5600_COUNTS_PER_REV;
    }
    if (s->cfg.invert) {
        delta = -delta;
    }

    const int32_t mag = abs(delta);
    if (mag > AS5600_DELTA_LIMIT) {
        s->st.overspeed_events++;
        lose_sync_locked(s); /* this close to half a rev the direction is a guess */
    } else if (mag > s->cfg.overspeed_delta) {
        s->st.overspeed_events++;
    }

    s->st.count += delta;
    s->st.last_delta = (int16_t)delta;
    s->st.raw = raw;
    s->st.sample_time_us = now;
    s->st.samples++;

    taskEXIT_CRITICAL(&s->mux);
    return ESP_OK;
}

bool as5600_get_count(as5600_t *s, int64_t *count)
{
    taskENTER_CRITICAL(&s->mux);
    *count = s->st.count;
    bool v = s->st.valid;
    taskEXIT_CRITICAL(&s->mux);
    return v;
}

void as5600_get_state(as5600_t *s, as5600_state_t *out)
{
    taskENTER_CRITICAL(&s->mux);
    *out = s->st;
    taskEXIT_CRITICAL(&s->mux);
}

void as5600_set_count(as5600_t *s, int64_t count)
{
    taskENTER_CRITICAL(&s->mux);
    s->st.count = count;
    /* Only trustworthy if we have a current reference sample with a magnet. */
    s->st.valid = s->primed && (s->st.status & AS5600_STATUS_MD);
    taskEXIT_CRITICAL(&s->mux);
}

esp_err_t as5600_read_diag(as5600_t *s, as5600_diag_t *out)
{
    memset(out, 0, sizeof(*out));

    /* Hold the bus so the snapshot is coherent and not interleaved. */
    if (!i2cbus_lock(s->dev.bus, 50)) {
        return ESP_ERR_TIMEOUT;
    }
    uint8_t b[3];
    esp_err_t err = i2cdev_read_regs(&s->dev, AS5600_REG_STATUS, b, 3);
    if (err == ESP_OK) {
        out->status = b[0];
        out->raw = decode_raw(&b[1]);
        err = i2cdev_read_u8(&s->dev, AS5600_REG_AGC, &out->agc);
    }
    if (err == ESP_OK) {
        err = i2cdev_read_u16_be(&s->dev, AS5600_REG_MAGNITUDE, &out->magnitude);
        out->magnitude &= 0x0FFF;
    }
    if (err == ESP_OK) {
        err = i2cdev_read_u8(&s->dev, AS5600_REG_ZMCO, &out->zmco);
        out->zmco &= 0x03;
    }
    if (err == ESP_OK) {
        err = i2cdev_read_u16_be(&s->dev, AS5600_REG_CONF, &out->conf);
        out->conf &= CONF_MASK;
    }
    i2cbus_unlock(s->dev.bus);
    return err;
}
