/*
 * swing_link.c - see swing_link.h.
 */
#include "swing_link.h"

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "espnow.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "swing";

#define RAD2DEG        57.29578f
#define MONITOR_MS     200   /* monitor task period */
#define PING_EVERY     5     /* monitor periods between pings: 1 s */
#define SEQ_RESET_GAP  1000  /* a seq jump bigger than this = sensor rebooted, not loss */

/* Written by the espnow rx task, read by everyone else. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static swing_pkt_t s_pkt;
static int64_t s_last_us;      /* 0 = never */
static int8_t s_rssi;
static uint32_t s_rx, s_lost;
static uint8_t s_mac[6];
static bool s_have_mac;

/* Written by the monitor task only. */
static volatile float s_rate_hz;
static volatile bool s_cmd_ok;

static void on_swing(const uint8_t src[6], const void *data, size_t len, int8_t rssi, void *ctx)
{
    (void)ctx;
    swing_pkt_t pkt;
    if (len != sizeof(pkt)) {
        ESP_LOGW(TAG, "swing packet is %u bytes, expected %u: swing_msg.h differs between boards?",
                 (unsigned)len, (unsigned)sizeof(pkt));
        return;
    }
    memcpy(&pkt, data, sizeof(pkt));

    bool new_mac = false;
    taskENTER_CRITICAL(&s_lock);
    if (!s_have_mac || memcmp(s_mac, src, 6) != 0) {
        memcpy(s_mac, src, 6);
        s_have_mac = true;
        new_mac = true;
    }
    if (s_last_us && !new_mac) {
        const uint16_t gap = (uint16_t)(pkt.seq - s_pkt.seq - 1); /* wraps correctly */
        if (gap < SEQ_RESET_GAP) {
            s_lost += gap;
        }
    }
    s_pkt = pkt;
    s_rssi = rssi;
    s_rx++;
    s_last_us = esp_timer_get_time();
    taskEXIT_CRITICAL(&s_lock);

    if (new_mac) {
        espnow_add_peer(src, NULL); /* so we can unicast pings back */
        ESP_LOGI(TAG, "sensor found: " MACSTR " (%d dBm)", MAC2STR(src), rssi);
    }
}

bool swing_link_get(swing_link_state_t *out)
{
    taskENTER_CRITICAL(&s_lock);
    out->pkt = s_pkt;
    out->rssi = s_rssi;
    out->rx = s_rx;
    out->lost = s_lost;
    memcpy(out->sensor_mac, s_mac, 6);
    const int64_t last = s_last_us;
    taskEXIT_CRITICAL(&s_lock);

    out->ever_seen = last != 0;
    const int64_t age_us = last ? esp_timer_get_time() - last : INT64_MAX;
    out->age_ms = age_us > (int64_t)UINT32_MAX * 1000 ? UINT32_MAX : (uint32_t)(age_us / 1000);
    out->connected = last && out->age_ms < SWING_LINK_TIMEOUT_MS;
    out->rate_hz = s_rate_hz;
    out->cmd_path_ok = s_cmd_ok;
    return out->connected;
}

/*
 * Every 200 ms: packet rate, connect/disconnect messages, status line.
 * Every 1 s: unicast ping to the sensor. Only this task sends from the winch,
 * so a tx_ok / tx_fail change since the last ping is that ping's ACK result.
 */
static void monitor_task(void *arg)
{
    (void)arg;
    bool was_connected = false;
    uint32_t rx_prev = 0, n = 0;
    espnow_stats_t st_prev = {0};
    bool ping_pending = false;
    cmd_pkt_t ping = {.cmd = CMD_PING};
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(MONITOR_MS));
        n++;

        swing_link_state_t s;
        swing_link_get(&s);

        /* rate over the last second */
        if (n % (1000 / MONITOR_MS) == 0) {
            s_rate_hz = (float)(s.rx - rx_prev);
            rx_prev = s.rx;
        }

        /* result of the previous ping */
        espnow_stats_t st;
        espnow_get_stats(&st);
        if (ping_pending && (st.tx_ok != st_prev.tx_ok || st.tx_fail != st_prev.tx_fail)) {
            const bool ok = st.tx_ok != st_prev.tx_ok;
            if (ok != s_cmd_ok) {
                ESP_LOGI(TAG, "winch -> sensor: %s", ok ? "OK (ping ACKed)" : "FAILED (no ACK)");
            }
            s_cmd_ok = ok;
            ping_pending = false;
        }

        /* send the next ping */
        if (s.ever_seen && n % PING_EVERY == 0) {
            if (ping_pending) {
                s_cmd_ok = false; /* last one never resolved */
            }
            st_prev = st;
            ping.seq++;
            ping_pending = ESPNOW_SEND_STRUCT(s.sensor_mac, MSG_CMD, ping) == ESP_OK;
        }

        /* connect / disconnect */
        if (s.connected != was_connected) {
            if (s.connected) {
                ESP_LOGI(TAG, "sensor -> winch: CONNECTED (" MACSTR ")", MAC2STR(s.sensor_mac));
            } else {
                ESP_LOGW(TAG, "sensor -> winch: LOST (no packet for %lu ms)", (unsigned long)s.age_ms);
                s_cmd_ok = false;
            }
            was_connected = s.connected;
        }

        if (SWING_LINK_LOG_MS && n % (SWING_LINK_LOG_MS / MONITOR_MS) == 0) {
            if (!s.ever_seen) {
                ESP_LOGI(TAG, "waiting for sensor...");
            } else if (s.connected) {
                ESP_LOGI(TAG, "seq %5u th %+6.2f %+6.2f deg thd %+7.2f %+7.2f dps | %3.0f Hz %d dBm lost %lu "
                              "age %lu ms | cmd %s%s",
                         s.pkt.seq, s.pkt.theta[0] * RAD2DEG, s.pkt.theta[1] * RAD2DEG,
                         s.pkt.theta_dot[0] * RAD2DEG, s.pkt.theta_dot[1] * RAD2DEG, s.rate_hz, s.rssi,
                         (unsigned long)s.lost, (unsigned long)s.age_ms, s.cmd_path_ok ? "OK" : "--",
                         (s.pkt.flags & SWING_F_READ_ERR) ? " IMU-ERR" : "");
            }
        }
    }
}

esp_err_t swing_link_start(void)
{
    espnow_config_t cfg = ESPNOW_CONFIG_DEFAULT();
    cfg.channel = SWING_CHANNEL;
    ESP_RETURN_ON_ERROR(espnow_init(&cfg), TAG, "espnow");
    ESP_RETURN_ON_ERROR(espnow_on(MSG_SWING, on_swing, NULL), TAG, "handler");
    BaseType_t ok = xTaskCreate(monitor_task, "swing_mon", 4096, NULL, 3, NULL);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
