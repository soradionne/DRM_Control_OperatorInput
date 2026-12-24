/*
 * swing_link.h - winch side of the sensor link.
 *
 * Starts ESP-NOW, receives swing_pkt_t from the sensor, and checks the link
 * both ways:
 *   sensor -> winch : a packet arrived within SWING_LINK_TIMEOUT_MS
 *   winch -> sensor : a unicast ping once a second was ACKed by the sensor's radio
 * Logs link changes and a status line to the console.
 *
 *   ESP_ERROR_CHECK(swing_link_start());
 *   swing_link_state_t s;
 *   if (swing_link_get(&s)) { use s.pkt.theta / s.pkt.theta_dot }
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "swing_msg.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SWING_LINK_TIMEOUT_MS 200 /* no packet this long = disconnected */
#define SWING_LINK_LOG_MS     200 /* status line period (5 Hz), 0 = only log changes */

typedef struct {
    bool connected;        /* sensor -> winch: fresh packet */
    bool cmd_path_ok;      /* winch -> sensor: last ping was ACKed */
    bool ever_seen;        /* at least one packet since boot */
    swing_pkt_t pkt;       /* latest packet */
    uint32_t age_ms;       /* since the latest packet */
    float rate_hz;         /* packets per second, over the last second */
    int8_t rssi;           /* dBm of the latest packet */
    uint32_t rx;           /* packets received */
    uint32_t lost;         /* gaps in seq */
    uint8_t sensor_mac[6];
} swing_link_state_t;

/* ESP-NOW up on SWING_CHANNEL, handler registered, monitor task started. */
esp_err_t swing_link_start(void);

/* Snapshot from any task. Returns out->connected. */
bool swing_link_get(swing_link_state_t *out);

#ifdef __cplusplus
}
#endif
