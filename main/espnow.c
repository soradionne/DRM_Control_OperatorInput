/*
 * espnow.c - see espnow.h.
 */
#include "espnow.h"

#include <string.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "soc/soc_caps.h"

static const char *TAG = "espnow";

#define ESPNOW_MAGIC 0xE5

const uint8_t ESPNOW_BROADCAST[ESPNOW_MAC_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

typedef struct {
    uint8_t src[ESPNOW_MAC_LEN];
    int8_t rssi;
    uint8_t type;
    uint8_t len; /* payload only, header stripped */
    uint8_t data[ESPNOW_MAX_PAYLOAD];
} rx_item_t;

typedef struct {
    bool used;
    uint8_t type;
    espnow_rx_cb_t cb;
    void *ctx;
} handler_t;

static QueueHandle_t s_rxq;
static handler_t s_handlers[ESPNOW_MAX_TYPES];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile espnow_stats_t s_stats;
static bool s_started;

/* ------------------------------------------------------------------ */
/* Callbacks: these run in the Wi-Fi task. Keep them short.            */
/* ------------------------------------------------------------------ */

static void on_send(const esp_now_send_info_t *info, esp_now_send_status_t status)
{
    (void)info;
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_stats.tx_ok++;
    } else {
        s_stats.tx_fail++;
    }
}

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (!info || !data || len < ESPNOW_HDR_LEN || len > ESPNOW_HDR_LEN + ESPNOW_MAX_PAYLOAD ||
        data[0] != ESPNOW_MAGIC) {
        s_stats.rx_foreign++;
        return;
    }
    rx_item_t item;
    memcpy(item.src, info->src_addr, ESPNOW_MAC_LEN);
    item.rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
    item.type = data[1];
    item.len = (uint8_t)(len - ESPNOW_HDR_LEN);
    memcpy(item.data, data + ESPNOW_HDR_LEN, item.len);
    if (xQueueSend(s_rxq, &item, 0) != pdTRUE) {
        s_stats.rx_dropped++; /* rx task is behind: drop, never block the Wi-Fi task */
    }
}

/* ------------------------------------------------------------------ */
/* Rx task: dispatches to the registered handlers.                     */
/* ------------------------------------------------------------------ */

static void rx_task(void *arg)
{
    (void)arg;
    rx_item_t item;
    for (;;) {
        if (xQueueReceive(s_rxq, &item, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        espnow_rx_cb_t cb = NULL;
        void *ctx = NULL;
        taskENTER_CRITICAL(&s_lock);
        for (int i = 0; i < ESPNOW_MAX_TYPES; i++) {
            if (s_handlers[i].used && s_handlers[i].type == item.type) {
                cb = s_handlers[i].cb;
                ctx = s_handlers[i].ctx;
                break;
            }
        }
        taskEXIT_CRITICAL(&s_lock);

        s_stats.rx++;
        if (cb) {
            cb(item.src, item.data, item.len, item.rssi, ctx);
        } else {
            s_stats.rx_unhandled++;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Init                                                                */
/* ------------------------------------------------------------------ */

static esp_err_t ok_if_done(esp_err_t err)
{
    /* "already initialised by someone else" is fine. */
    return err == ESP_ERR_INVALID_STATE ? ESP_OK : err;
}

static esp_err_t wifi_up(const espnow_config_t *cfg)
{
    esp_err_t err = nvs_flash_init(); /* Wi-Fi keeps calibration data in NVS */
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_RETURN_ON_ERROR(nvs_flash_erase(), TAG, "nvs erase");
        err = nvs_flash_init();
    }
    ESP_RETURN_ON_ERROR(err, TAG, "nvs init");
    ESP_RETURN_ON_ERROR(ok_if_done(esp_netif_init()), TAG, "netif init");
    ESP_RETURN_ON_ERROR(ok_if_done(esp_event_loop_create_default()), TAG, "event loop");

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&wcfg), TAG, "wifi init");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "storage");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "mode");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "start");

    const bool is_5g = cfg->channel > 14;
#if SOC_WIFI_SUPPORT_5G
    ESP_RETURN_ON_ERROR(esp_wifi_set_band_mode(is_5g ? WIFI_BAND_MODE_5G_ONLY : WIFI_BAND_MODE_2G_ONLY), TAG,
                        "band mode");
#else
    ESP_RETURN_ON_FALSE(!is_5g, ESP_ERR_NOT_SUPPORTED, TAG, "channel %u is 5 GHz: this chip is 2.4 GHz only",
                        cfg->channel);
#endif

    if (cfg->long_range) {
        ESP_RETURN_ON_FALSE(!is_5g, ESP_ERR_NOT_SUPPORTED, TAG, "long range is 2.4 GHz only");
        ESP_RETURN_ON_ERROR(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G |
                                                                   WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR),
                            TAG, "protocol LR");
    }

    ESP_RETURN_ON_ERROR(esp_wifi_set_channel(cfg->channel, WIFI_SECOND_CHAN_NONE), TAG, "channel %u",
                        cfg->channel);
    ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), TAG, "power save off"); /* lowest latency */
    return ESP_OK;
}

esp_err_t espnow_init(const espnow_config_t *cfg_in)
{
    ESP_RETURN_ON_FALSE(!s_started, ESP_ERR_INVALID_STATE, TAG, "already started");
    const espnow_config_t def = ESPNOW_CONFIG_DEFAULT();
    const espnow_config_t *cfg = cfg_in ? cfg_in : &def;
    ESP_RETURN_ON_FALSE(cfg->channel >= 1 && cfg->rx_queue_len > 0, ESP_ERR_INVALID_ARG, TAG, "bad config");

    s_rxq = xQueueCreate(cfg->rx_queue_len, sizeof(rx_item_t));
    ESP_RETURN_ON_FALSE(s_rxq, ESP_ERR_NO_MEM, TAG, "rx queue");

    ESP_RETURN_ON_ERROR(wifi_up(cfg), TAG, "wifi");
    ESP_RETURN_ON_ERROR(esp_now_init(), TAG, "esp_now_init");
    ESP_RETURN_ON_ERROR(esp_now_register_send_cb(on_send), TAG, "send cb");
    ESP_RETURN_ON_ERROR(esp_now_register_recv_cb(on_recv), TAG, "recv cb");
    if (cfg->pmk) {
        ESP_RETURN_ON_ERROR(esp_now_set_pmk(cfg->pmk), TAG, "pmk");
    }
    ESP_RETURN_ON_ERROR(espnow_add_peer(ESPNOW_BROADCAST, NULL), TAG, "broadcast peer");

    BaseType_t ok = xTaskCreate(rx_task, "espnow_rx", cfg->rx_task_stack, NULL, cfg->rx_task_prio, NULL);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "rx task");
    s_started = true;

    uint8_t mac[ESPNOW_MAC_LEN];
    espnow_get_mac(mac);
    ESP_LOGI(TAG, "up on channel %u%s, my MAC " MACSTR, cfg->channel, cfg->long_range ? " (LR)" : "",
             MAC2STR(mac));
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* Peers, handlers, sending                                            */
/* ------------------------------------------------------------------ */

esp_err_t espnow_add_peer(const uint8_t mac[ESPNOW_MAC_LEN], const uint8_t *lmk)
{
    ESP_RETURN_ON_FALSE(mac, ESP_ERR_INVALID_ARG, TAG, "null mac");
    if (esp_now_is_peer_exist(mac)) {
        return ESP_OK;
    }
    esp_now_peer_info_t p = {
        .channel = 0, /* = the channel we are on */
        .ifidx = WIFI_IF_STA,
        .encrypt = lmk != NULL,
    };
    memcpy(p.peer_addr, mac, ESPNOW_MAC_LEN);
    if (lmk) {
        memcpy(p.lmk, lmk, ESP_NOW_KEY_LEN);
    }
    esp_err_t err = esp_now_add_peer(&p);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add peer " MACSTR ": %s", MAC2STR(mac), esp_err_to_name(err));
    }
    return err;
}

esp_err_t espnow_remove_peer(const uint8_t mac[ESPNOW_MAC_LEN])
{
    ESP_RETURN_ON_FALSE(mac, ESP_ERR_INVALID_ARG, TAG, "null mac");
    return esp_now_del_peer(mac);
}

esp_err_t espnow_on(uint8_t type, espnow_rx_cb_t cb, void *ctx)
{
    esp_err_t err = ESP_ERR_NO_MEM;
    taskENTER_CRITICAL(&s_lock);
    int free_slot = -1;
    for (int i = 0; i < ESPNOW_MAX_TYPES; i++) {
        if (s_handlers[i].used && s_handlers[i].type == type) {
            free_slot = i; /* replace / remove existing */
            break;
        }
        if (!s_handlers[i].used && free_slot < 0) {
            free_slot = i;
        }
    }
    if (free_slot >= 0) {
        s_handlers[free_slot] = (handler_t){.used = cb != NULL, .type = type, .cb = cb, .ctx = ctx};
        err = ESP_OK;
    }
    taskEXIT_CRITICAL(&s_lock);
    return err;
}

esp_err_t espnow_send(const uint8_t dst[ESPNOW_MAC_LEN], uint8_t type, const void *data, size_t len)
{
    if (!s_started || !dst || (len && !data) || len > ESPNOW_MAX_PAYLOAD) {
        s_stats.tx_rejected++;
        return s_started ? ESP_ERR_INVALID_ARG : ESP_ERR_INVALID_STATE;
    }
    uint8_t buf[ESPNOW_HDR_LEN + ESPNOW_MAX_PAYLOAD];
    buf[0] = ESPNOW_MAGIC;
    buf[1] = type;
    if (len) {
        memcpy(buf + ESPNOW_HDR_LEN, data, len);
    }
    /* esp_now_send copies the frame, so buf can live on the stack. */
    esp_err_t err = esp_now_send(dst, buf, ESPNOW_HDR_LEN + len);
    if (err != ESP_OK) {
        s_stats.tx_rejected++; /* ESP_ERR_ESPNOW_NO_MEM = sending faster than the radio can */
    }
    return err;
}

void espnow_get_mac(uint8_t mac[ESPNOW_MAC_LEN])
{
    esp_read_mac(mac, ESP_MAC_WIFI_STA); /* from eFuse: works before espnow_init() too */
}

void espnow_get_stats(espnow_stats_t *out)
{
    /* 32-bit counters, single writer each: a slightly stale copy is fine. */
    memcpy(out, (const void *)&s_stats, sizeof(*out));
}
