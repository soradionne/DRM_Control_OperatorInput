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
 * CYCLE: one flick at an extreme of the swing gives one retract and one deploy,
 *        then the winch stops. T is one full swing, 2 pi sqrt(length / g):
 *
 *            0 T            flick, at an extreme. Wait
 *            0.35 - 0.62 T  retract, through the opposite extreme (line pull is low)
 *            0.62 - 0.90 T  deploy, through the bottom (line pull is high)
 *            1 T            back at the extreme of the flick: flick again
 *
 *        The retract is ended by the clock, the deploy by the line being back at
 *        the target. So a slow winch moves less line, but still returns to the
 *        same length.
 *        A flick is ignored until the deploy starts. One during the deploy starts
 *        the next cycle, and the line finishes its way back during the wait.
 *
 * Call everything from one task.
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Cycle timing as fractions of T, from the swing simulator. */
#define DAMP_RETRACT_AT 0.35f
#define DAMP_DEPLOY_AT  0.62f

typedef struct {
    float max_in_s;       /* no speed command is ever above this */
    float kp;             /* hold: in/s per inch of length error */
    float hold_max_in_s;  /* hold: fastest correction */
    float tol_in;         /* hold: close enough, stop correcting */
    float resume_in;      /* hold: start correcting again (> tol_in) */
    float leash_in;       /* the stick can't push the target further than this from the line */
    float min_in, max_in; /* target limits */
    float accel_in_s2;    /* cycle: line acceleration. The caller ramps the speed command at this */
    float cycle_min_in;   /* cycle: refuse below this line length */
    float rig_in;         /* cycle: fixed towline length that the line counter does not see */
} damp_cfg_t;

typedef struct {
    damp_cfg_t cfg;
    float target_in;
    bool settled;         /* hold: inside the tolerance band */

    bool cycling;
    float t_s;            /* since the flick */
    float period_s;       /* T */
    float retract_s;      /* when to start retracting */
    float turn_s;         /* when to start slowing down, to turn around at DAMP_DEPLOY_AT */
} damp_t;

void damp_init(damp_t *d, const damp_cfg_t *cfg);

/* Cancel any cycle and hold the line where it is now. */
void damp_capture(damp_t *d, float len_in);

/* The operator's flick. g_in_s2: gravity the payload feels. Returns false if the
 * line is too short, or a cycle is running that isn't deploying yet. */
bool damp_flick(damp_t *d, float g_in_s2);

/* One control step: the speed command, in/s. can_retract / can_payout = false
 * keeps the target from building up on the blocked side. stick_in_s is ignored
 * during a cycle. */
float damp_step(damp_t *d, float len_in, float stick_in_s, bool can_retract, bool can_payout,
                float dt_s);

#ifdef __cplusplus
}
#endif
