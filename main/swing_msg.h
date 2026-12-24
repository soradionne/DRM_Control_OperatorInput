/*
 * swing_msg.h - the messages both boards exchange. Copy the SAME file into
 * both projects; if it differs between them, structs won't line up.
 */
#pragma once

#include <assert.h>
#include <stdint.h>

/* Radio channel both boards use. 1-13, or 36+ once both are C5s on 5 GHz. */
#define SWING_CHANNEL 1

/* Message types (espnow header byte). Add new ones, never renumber. */
enum {
    MSG_SWING = 1, /* sensor -> main: swing_pkt_t, 100 Hz */
    MSG_CMD = 2,   /* main -> sensor: cmd_pkt_t (not used by the sensor yet) */
};

/* Sensor -> main */
#define SWING_F_READ_ERR 0x02 /* an IMU read failed since the last packet */

typedef struct __attribute__((packed)) {
    uint16_t seq;       /* detect drops */
    uint32_t t_ms;      /* sensor time */
    float theta[2];     /* rad */
    float theta_dot[2]; /* rad/s */
    uint8_t flags;
} swing_pkt_t;
static_assert(sizeof(swing_pkt_t) == 23, "swing_pkt_t layout changed");

/* Main -> sensor. Placeholder: extend as needed. */
enum {
    CMD_PING = 0,
    CMD_RECALIBRATE = 1,
};

typedef struct __attribute__((packed)) {
    uint8_t cmd;
    uint16_t seq;
    int32_t arg;
} cmd_pkt_t;
static_assert(sizeof(cmd_pkt_t) == 7, "cmd_pkt_t layout changed");
