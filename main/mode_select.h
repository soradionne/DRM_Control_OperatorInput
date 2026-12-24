/*
 * mode_select.h - one six-button selector -> mode, ratchet and bump.
 *
 * Plain C, no hardware access. Buttons are numbered 1..6 like on the radio.
 *
 *   1  LOCKED   ratchet locked, motor off
 *   2  MANUAL   ratchet open
 *   3  HOLD     ratchet open. LOCKED instead while the line length isn't valid
 *   4, 5        spare: the mode stays as it was
 *   6  ZERO     ratchet locked, motor off. Pressing it zeroes the line counter
 *
 * BUMP: every time the ratchet goes from locked to open, the lock servo moves
 *       first and bump_delay_s later the motor reels in for bump_ticks to unload
 *       the ratchet. It waits for arming. No other driving until it is done.
 *
 * START: stays LOCKED until button 1 or 6 has been seen once, so a restart can
 *        never open the ratchet or bump by itself.
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { MODE_LOCKED, MODE_MANUAL, MODE_HOLD, MODE_ZERO } winch_mode_t;

typedef struct {
    float settle_s;     /* a button counts once it has been steady this long */
    float bump_delay_s; /* lock servo travel time before the bump */
    int bump_ticks;     /* length of the bump, in calls of mode_select_step() */
} mode_select_cfg_t;

typedef struct {
    mode_select_cfg_t cfg;
    int seen, button;   /* button now, and the last one that settled (0 = none) */
    float seen_s;
    int picked;         /* last settled button that isn't a spare */
    bool started;       /* button 1 or 6 seen since power-up */
    bool bump_due;
    float open_s;
    int bump_left;

    /* results of the last step */
    winch_mode_t mode;
    bool ratchet_open;
    bool zero;          /* zero the line counter now (one step) */
    bool bump;          /* reel in at full power now */
    bool drive;         /* the mode may run the motor */
} mode_select_t;

void mode_select_init(mode_select_t *m, const mode_select_cfg_t *cfg);

/* Button 1..6 for a channel value in us, 0 if it is between two buttons. */
int mode_select_button(int us);

/* One control step, only while the radio link is up. */
void mode_select_step(mode_select_t *m, int us, bool armed, bool length_ok, float dt_s);

/* Radio link lost: the ratchet stays as it is, any bump stops. */
void mode_select_link_lost(mode_select_t *m);

const char *mode_name(winch_mode_t mode);

#ifdef __cplusplus
}
#endif
