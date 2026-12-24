/*
 * velocity_control.c - see velocity_control.h.
 */
#include "velocity_control.h"

#include <math.h>
#include <string.h>

#define OUT_MAX_PCT 100.0f

static inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ------------------------------------------------------------------ */
/* Speed estimator                                                     */
/* ------------------------------------------------------------------ */

void vel_est_init(vel_est_t *e, float tau_s)
{
    memset(e, 0, sizeof(*e));
    e->tau_s = tau_s;
}

void vel_est_reset(vel_est_t *e)
{
    e->primed = false;
    e->vel_in_s = 0.0f;
}

void vel_est_rebase(vel_est_t *e)
{
    e->primed = false;
}

float vel_est_update(vel_est_t *e, double pos_in, int64_t sample_us)
{
    if (!e->primed) {
        e->primed = true;
        e->last_pos_in = pos_in;
        e->last_us = sample_us;
        return e->vel_in_s;
    }
    const float dt = (float)(sample_us - e->last_us) * 1e-6f;
    if (dt <= 0.0f) {
        return e->vel_in_s; /* no new sample since last time */
    }
    const float raw = (float)(pos_in - e->last_pos_in) / dt;
    e->vel_in_s += (raw - e->vel_in_s) * (dt / (e->tau_s + dt));
    e->last_pos_in = pos_in;
    e->last_us = sample_us;
    return e->vel_in_s;
}

/* ------------------------------------------------------------------ */
/* Speed controller                                                    */
/* ------------------------------------------------------------------ */

void vel_ctrl_init(vel_ctrl_t *c, const vel_ctrl_config_t *cfg)
{
    memset(c, 0, sizeof(*c));
    c->cfg = *cfg;
}

void vel_ctrl_reset(vel_ctrl_t *c)
{
    c->setpoint_in_s = 0.0f;
    c->i_pct = 0.0f;
    c->out_pct = 0.0f;
    c->stall_s = 0.0f;
    c->fault = false;
}

float vel_ctrl_step(vel_ctrl_t *c, float cmd_in_s, float vel_in_s, bool can_retract,
                    bool can_payout, float dt_s)
{
    if (c->fault) {
        c->out_pct = 0.0f;
        return 0.0f;
    }

    /* A blocked direction is just an output limit of 0 on that side. */
    const float out_lo = can_retract ? -OUT_MAX_PCT : 0.0f;
    const float out_hi = can_payout ? OUT_MAX_PCT : 0.0f;

    /* Slew-limit the setpoint, but drop it at once when its direction is blocked. */
    const float step = c->cfg.accel_in_s2 * dt_s;
    c->setpoint_in_s += clampf(cmd_in_s - c->setpoint_in_s, -step, step);
    if ((!can_retract && c->setpoint_in_s < 0.0f) || (!can_payout && c->setpoint_in_s > 0.0f)) {
        c->setpoint_in_s = 0.0f;
    }

    const float err = c->setpoint_in_s - vel_in_s;
    const float base = c->cfg.kff * c->setpoint_in_s + c->cfg.kp * err;

    /* Anti-windup: don't integrate further into a limit, always allow backing out of it. */
    const float want = base + c->i_pct;
    const bool pushing_limit = (want >= out_hi && err > 0.0f) || (want <= out_lo && err < 0.0f);
    if (!pushing_limit) {
        c->i_pct = clampf(c->i_pct + c->cfg.ki * err * dt_s, -c->cfg.i_max_pct, c->cfg.i_max_pct);
    }
    c->out_pct = clampf(base + c->i_pct, out_lo, out_hi);

    /* Stall check: flat out, and the line isn't going that way. */
    const bool pinned = fabsf(c->out_pct) >= OUT_MAX_PCT - 0.5f;
    const float along = c->out_pct > 0.0f ? vel_in_s : -vel_in_s;
    if (pinned && along < c->cfg.stall_in_s) {
        c->stall_s += dt_s;
        if (c->stall_s * 1000.0f >= (float)c->cfg.stall_ms) {
            c->fault = true;
            c->out_pct = 0.0f;
        }
    } else {
        c->stall_s = 0.0f;
    }
    return c->out_pct;
}

float vel_limit_to_range(float cmd_in_s, double pos_in, double min_in, double max_in,
                         float decel_in_s2)
{
    /* v = sqrt(2 * a * distance): the fastest speed that can still stop in time. */
    const float room_out = (float)(max_in - pos_in);
    const float room_in = (float)(pos_in - min_in);
    const float v_out = room_out > 0.0f ? sqrtf(2.0f * decel_in_s2 * room_out) : 0.0f;
    const float v_in = room_in > 0.0f ? sqrtf(2.0f * decel_in_s2 * room_in) : 0.0f;
    return clampf(cmd_in_s, -v_in, v_out);
}
