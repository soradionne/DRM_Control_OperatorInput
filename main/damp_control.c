/*
 * damp_control.c - see damp_control.h.
 */
#include "damp_control.h"

#include <math.h>
#include <string.h>

#define PI 3.1415927f
#ifndef MOVE_MAX_FRAC
#define MOVE_MAX_FRAC 0.25f /* longest move, as a fraction of T: more would overlap */
#endif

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
    d->queued = false;
    d->settled = true;
    d->target_in = clampf(len_in, d->cfg.min_in, d->cfg.max_in);
}

/* Swing rate in rad/s with this much line out. */
static float swing_rate(const damp_t *d, float len_in)
{
    return sqrtf(d->g_in_s2 / fmaxf(len_in + d->cfg.rig_in, 1.0f));
}

/* Start a cycle on line length len_in, phase rad after the flick. */
static bool cycle_start(damp_t *d, float len_in, float phase)
{
    const float a = d->cfg.accel_in_s2, vm = d->cfg.max_in_s;
    const float swing_in = len_in + d->cfg.rig_in; /* what actually swings */
    d->stroke_in = fminf(d->cfg.stroke_want_in, d->cfg.max_in - len_in);
    if (len_in < d->cfg.cycle_min_in || d->stroke_in <= 0.0f) {
        return false;
    }
    d->period_s = 2.0f * PI * sqrtf(swing_in / d->g_in_s2);
    d->move_s = d->stroke_in <= vm * vm / a ? 2.0f * sqrtf(d->stroke_in / a) : d->stroke_in / vm + vm / a;
    const float longest = d->period_s * MOVE_MAX_FRAC;
    d->stroke_cut = d->move_s > longest;
    if (d->stroke_cut) {
        d->move_s = longest;
        d->stroke_in = 0.5f * a * longest <= vm ? 0.25f * a * longest * longest : vm * (longest - vm / a);
    }
    d->t_s = 0.0f;
    d->phase = phase;
    d->payout_at_s = -1.0f;
    d->reel_at_s = -1.0f;
    d->queued = false;
    d->cycling = true;
    return true;
}

bool damp_flick(damp_t *d, float len_in, float g_in_s2)
{
    if (g_in_s2 <= 0.0f) {
        return false;
    }
    if (d->cycling) {
        if (d->queued || d->reel_at_s < 0.0f) {
            return false;
        }
        d->g_in_s2 = g_in_s2;
        d->queue_phase = 0.0f;
        d->queued = true;
        return true;
    }
    d->g_in_s2 = g_in_s2;
    return cycle_start(d, len_in, 0.0f);
}

/* Start time of a move whose middle should fall on phase `mid`, or < 0 if it is
 * not time yet. avg_in: average line length over the first half of the move. */
static float move_start(const damp_t *d, float mid, float avg_in, float dt_s)
{
    const float rate = swing_rate(d, avg_in);
    const float late_s = (d->phase - mid) / rate + 0.5f * d->move_s;
    return late_s < 0.0f ? -1.0f : d->t_s - fminf(late_s, dt_s); /* never start partway up the ramp */
}

/* Ramps up and down at accel, topped at max_in_s. Starts at t = 0, lasts move_s. */
static float spike(const damp_t *d, float t)
{
    if (t <= 0.0f || t >= d->move_s) {
        return 0.0f;
    }
    return fminf(d->cfg.accel_in_s2 * fminf(t, d->move_s - t), d->cfg.max_in_s);
}

float damp_step(damp_t *d, float len_in, float stick_in_s, bool can_retract, bool can_payout,
                float dt_s)
{
    if (d->cycling) {
        const float dphase = swing_rate(d, len_in) * dt_s;
        d->t_s += dt_s;
        d->phase += dphase;
        d->queue_phase += dphase;
        if (d->reel_at_s >= 0.0f && d->t_s >= d->reel_at_s + d->move_s) {
            d->cycling = d->queued && cycle_start(d, d->target_in, d->queue_phase);
        }
        if (d->cycling) {
            /* In its first half a move shifts the line by a fifth of the stroke on average. */
            const float shift = 0.2f * d->stroke_in;
            if (d->payout_at_s < 0.0f) {
                d->payout_at_s = move_start(d, 0.5f * PI, len_in + shift, dt_s);
            } else if (d->reel_at_s < 0.0f && d->t_s >= d->payout_at_s + d->move_s) {
                d->reel_at_s = move_start(d, PI, len_in - shift, dt_s);
            }
            return (d->payout_at_s < 0.0f ? 0.0f : spike(d, d->t_s - d->payout_at_s)) -
                   (d->reel_at_s < 0.0f ? 0.0f : spike(d, d->t_s - d->reel_at_s));
        }
        d->settled = false; /* trim back to the target */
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
