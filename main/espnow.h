/*
 * espnow.h - small bidirectional ESP-NOW layer, same code on every board.
 *
 * - Brings up Wi-Fi in the minimum way ESP-NOW needs (STA, not connected,
 *   fixed channel, no power save).
 * - Every message carries a 2-byte header: a magic byte (ignores stray
 *   ESP-NOW traffic from other devices) and a message type you choose.
 * - Receive handlers are registered per type and run in this module's own
 *   task, NOT in the Wi-Fi task, so they may log and take a little time.
 * - Works on ESP32-C3 today. On a 5 GHz-capable chip (ESP32-C5) pass a
 *   5 GHz channel (36, 40, ...) and it switches band. Both ends must use
 *   the same channel.
 *
 *   espnow_config_t cfg = ESPNOW_CONFIG_DEFAULT();
 *   ESP_ERROR_CHECK(espnow_init(&cfg));
 *   espnow_on(MSG_CMD, on_cmd, NULL);                    // receive
 *   ESPNOW_SEND_STRUCT(ESPNOW_BROADCAST, MSG_SWING, pkt); // send
 *
 * Call from task context. espnow_send() is safe from any task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ESPNOW_MAC_LEN     6
#define ESPNOW_HDR_LEN     2
/* 250-byte ESP-NOW v1 frame minus our header. v1 keeps it compatible with any peer. */
#define ESPNOW_MAX_PAYLOAD (250 - ESPNOW_HDR_LEN)
#define ESPNOW_MAX_TYPES   16 /* distinct message types with a handler */

extern const uint8_t ESPNOW_BROADCAST[ESPNOW_MAC_LEN];

typedef struct {
    uint8_t channel;      /* 1-13 (2.4 GHz) or 36+ (5 GHz, C5 only). Same on both ends. */
    bool long_range;      /* 802.11 LR mode: more range, lower rate. 2.4 GHz only, both ends. */
    const uint8_t *pmk;   /* 16-byte primary key for encrypted peers, or NULL */
    uint8_t rx_queue_len; /* received messages buffered for the rx task */
    UBaseType_t rx_task_prio;
    uint32_t rx_task_stack;
} espnow_config_t;

#define ESPNOW_CONFIG_DEFAULT()                                                 \
    { .channel = 1, .long_range = false, .pmk = NULL, .rx_queue_len = 8,        \
      .rx_task_prio = 6, .rx_task_stack = 4096 }

/* Called in the espnow rx task for each message of the registered type. */
typedef void (*espnow_rx_cb_t)(const uint8_t src[ESPNOW_MAC_LEN], const void *data, size_t len, int8_t rssi,
                               void *ctx);

typedef struct {
    uint32_t tx_ok;       /* delivered: unicast got an ACK; broadcast left the radio */
    uint32_t tx_fail;     /* unicast with no ACK after retries */
    uint32_t tx_rejected; /* espnow_send() refused it (queue full, bad args, no peer) */
    uint32_t rx;          /* valid messages received */
    uint32_t rx_dropped;  /* rx queue was full */
    uint32_t rx_foreign;  /* not ours (bad magic or too short) */
    uint32_t rx_unhandled;/* ours, but no handler for that type */
} espnow_stats_t;

/* Wi-Fi + ESP-NOW up, broadcast peer added. Initialises NVS and the default
 * event loop if nobody has yet. */
esp_err_t espnow_init(const espnow_config_t *cfg);

/* Add a peer. lmk: 16-byte key for encryption (needs cfg.pmk), or NULL.
 * Adding one that already exists is not an error. */
esp_err_t espnow_add_peer(const uint8_t mac[ESPNOW_MAC_LEN], const uint8_t *lmk);
esp_err_t espnow_remove_peer(const uint8_t mac[ESPNOW_MAC_LEN]);

/* Register (or replace, or with cb = NULL remove) the handler for a type. */
esp_err_t espnow_on(uint8_t type, espnow_rx_cb_t cb, void *ctx);

/* Queue one message. Returns at once; delivery shows up in the stats.
 * dst must be a peer (ESPNOW_BROADCAST always is). len <= ESPNOW_MAX_PAYLOAD. */
esp_err_t espnow_send(const uint8_t dst[ESPNOW_MAC_LEN], uint8_t type, const void *data, size_t len);

/* Send a whole struct variable (not a pointer). */
#define ESPNOW_SEND_STRUCT(dst, type, s) espnow_send((dst), (type), &(s), sizeof(s))

/* This board's station MAC: what the other board uses as peer address. */
void espnow_get_mac(uint8_t mac[ESPNOW_MAC_LEN]);

void espnow_get_stats(espnow_stats_t *out);

#ifdef __cplusplus
}
#endif
