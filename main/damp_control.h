/*
 * damp_control.h - hold a line length, and damp swing on an operator's flick.
 *
 * Plain C, no hardware access. Every step returns ONE speed command, which the
 * caller feeds to the velocity controller. Sign: + = pay out, - = retract.
 *
 * HOLD:  speed = stick speed + kp * (target - length). The stick moves the target.
 *        Within tol_in of the target the command is 0, and the velocity loop
 *        holds the load there. It starts correcting again beyond resume_in.
 *
 * CYCLE: the operator flicks at one extreme of the swing. Fixed at the flick:
 *            T  = 2 pi sqrt(L / g)              L = line length + rig_in
 *            stroke = stroke_want_in, less if the line would pass max_in
 *            move   = shortest time that covers it at max accel: a triangle,
 *                     or a flat-topped one if it would pass max_in_s
 *        If move would exceed T/4, it is held at T/4 and the stroke shrinks to
 *        what accel and max_in_s can cover in that time.
 *        The timing follows the MEASURED length: every step adds
 *        sqrt(g / L now) * dt to the swing phase, which is 0 at the flick.
 *            pay out, centered on phase pi/2    at the bottom (high tension)
 *            reel in, centered on phase pi      at the other extreme (low tension)
 *        then back to HOLD on the same target, which trims what is left.
 *        The reel-in never starts before the pay-out is over.
 *        A flick at that other extreme, while the line is still reeling in, is
 *        kept and starts the next cycle, so every extreme can be used.
 *
 * Call everything from one task.
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float max_in_s;       /* no speed command is ever above this */
    float kp;             /* hold: in/s per inch of length error */
    float hold_max_in_s;  /* hold: fastest correction */
    float tol_in;         /* hold: close enough, stop correcting */
    float resume_in;      /* hold: start correcting again (> tol_in) */
    float leash_in;       /* the stick can't push the target further than this from the line */
    float min_in, max_in; /* target limits */
    float accel_in_s2;    /* cycle: max line acceleration. Keep below g or the line goes slack */
    float stroke_want_in; /* cycle: line to pay out and reel back in */
    float cycle_min_in;   /* cycle: refuse below this line length */
    float rig_in;         /* cycle: fixed towline length that the line counter does not see */
} damp_cfg_t;

typedef struct {
    damp_cfg_t cfg;
    float target_in;
    bool settled;         /* hold: inside the tolerance band */

    bool cycling;
    float t_s;            /* since the flick */
    float period_s;       /* T at the flick, for the log */
    float phase;          /* swing since the flick, rad */
    float move_s;         /* duration of each move */
    float payout_at_s;    /* start of the pay-out, < 0 until it starts */
    float reel_at_s;      /* start of the reel-in, < 0 until it starts */
    float stroke_in;      /* what each move covers */
    bool stroke_cut;      /* accel or max_in_s can't cover the wanted stroke in T/4 */

    bool queued;          /* flicked again during the reel-in: another cycle follows */
    float queue_phase;    /* swing since that flick, rad */
    float g_in_s2;        /* at the last flick */
} damp_t;

void damp_init(damp_t *d, const damp_cfg_t *cfg);

/* Cancel any cycle and hold the line where it is now. */
void damp_capture(damp_t *d, float len_in);

/* The operator's flick. g_in_s2: gravity the payload feels. Returns false if the
 * line is too short, or at max_in, or a cycle is running that isn't reeling in yet. */
bool damp_flick(damp_t *d, float len_in, float g_in_s2);

/* One control step: the speed command, in/s. can_retract / can_payout = false
 * keeps the target from building up on the blocked side. stick_in_s is ignored
 * during a cycle. */
float damp_step(damp_t *d, float len_in, float stick_in_s, bool can_retract, bool can_payout,
                float dt_s);

#ifdef __cplusplus
}
#endif
