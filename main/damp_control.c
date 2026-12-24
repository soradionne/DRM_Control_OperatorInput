/*
 * damp_control.c - see damp_control.h.
 */
#include "damp_control.h"

#include <math.h>
#include <string.h>

#include "velocity_control.h"

#define PI 3.1415927f

static inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void damp_init(damp_t *d, const damp_cfg_t *cfg)
{
    memset(d, 0, sizeof(*d));
    d->cfg = *cfg;
}

void damp_capture(damp_t *d, float len_in)
{
    d->cycling = false;
    d->settled = true;
    d->target_in = clampf(len_in, d->cfg.min_in, d->cfg.max_in);
}

bool damp_flick(damp_t *d, float g_in_s2)
{
    if (g_in_s2 <= 0.0f || d->target_in < d->cfg.cycle_min_in || (d->cycling && d->t_s < d->turn_s)) {
        return false;
    }
    d->period_s = 2.0f * PI * sqrtf((d->target_in + d->cfg.rig_in) / g_in_s2);
    d->retract_s = DAMP_RETRACT_AT * d->period_s;
    /* Slowing down takes as long as speeding up, at most half of the retract. */
    const float deploy_s = DAMP_DEPLOY_AT * d->period_s;
    d->turn_s = deploy_s - fminf(d->cfg.max_in_s / d->cfg.accel_in_s2, 0.5f * (deploy_s - d->retract_s));
    d->t_s = 0.0f;
    d->cycling = true;
    return true;
}

float damp_step(damp_t *d, float len_in, float stick_in_s, bool can_retract, bool can_payout,
                float dt_s)
{
    if (d->cycling) {
        d->t_s += dt_s;
        if (d->t_s >= d->retract_s && d->t_s < d->turn_s) {
            return -d->cfg.max_in_s;
        }
        if (d->target_in - len_in > d->cfg.resume_in) {
            /* Deploy, slowing down in time to stop at the target. */
            return vel_limit_to_range(d->cfg.max_in_s, len_in, d->cfg.min_in, d->target_in, d->cfg.accel_in_s2);
        }
        if (d->t_s >= d->turn_s) {
            d->cycling = false; /* back at the target: hold it */
        }
        stick_in_s = 0.0f;
    }

    /* The stick moves the target, but never far from the line or into a block. */
    if (stick_in_s != 0.0f) {
        d->target_in = clampf(d->target_in + stick_in_s * dt_s, len_in - d->cfg.leash_in,
                              len_in + d->cfg.leash_in);
    }
    if (!can_retract) {
        d->target_in = fmaxf(d->target_in, len_in);
    }
    if (!can_payout) {
        d->target_in = fminf(d->target_in, len_in);
    }
    d->target_in = clampf(d->target_in, d->cfg.min_in, d->cfg.max_in);

    const float err = d->target_in - len_in;
    if (stick_in_s != 0.0f || fabsf(err) > d->cfg.resume_in) {
        d->settled = false;
    } else if (fabsf(err) < d->cfg.tol_in) {
        d->settled = true;
    }
    if (d->settled) {
        return 0.0f;
    }
    const float v = stick_in_s + clampf(d->cfg.kp * err, -d->cfg.hold_max_in_s, d->cfg.hold_max_in_s);
    return clampf(v, -d->cfg.max_in_s, d->cfg.max_in_s);
}
