/*
 * damp_test.c - desktop test: the real damp_control.c + velocity_control.c
 * driving a simulated winch (assumed numbers, not measured) and pendulum.
 *
 *   gcc -Imain test/damp_test.c main/damp_control.c main/velocity_control.c -lm -o damp_test
 */
#include <math.h>
#include <stdio.h>

#include "damp_control.h"
#include "velocity_control.h"

#define G 386.09f
#define DEG 57.29578f
#define RIG 7.09f       /* in, swings but is not counted */
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)

static const damp_cfg_t CFG = {30, 4, 24, .10f, .25f, 6, 0, 132, .5f * G, 12, RIG};

typedef struct { float L, v, th, w, lag, in_top, out_top; damp_t d; vel_ctrl_t c; vel_est_t e; double t; int rev; float lo; } sim_t;

/* in_top, out_top: line speed flat out. */
static void sim_init(sim_t *s, float len, float amp_deg, float lag, float in_top, float out_top)
{
    const vel_ctrl_config_t vc = {2.5f, 2, 20, 100, 108, 1, 500};
    *s = (sim_t){.L = len, .th = amp_deg / DEG, .lag = lag, .in_top = in_top, .out_top = out_top, .lo = len};
    damp_init(&s->d, &CFG);
    damp_capture(&s->d, len);
    vel_ctrl_init(&s->c, &vc);
    vel_est_init(&s->e, .02f);
}

/* 5 ms: same sequence as app_main. Winch: 25 % breakaway, first-order lag. */
static void tick(sim_t *s, float stick, bool ret, bool pay)
{
    const float dt = .005f, prev = s->c.out_pct;
    vel_est_update(&s->e, s->L, (int64_t)(s->t * 1e6) + 1);
    float cmd = damp_step(&s->d, s->L, stick, ret, pay, dt);
    s->c.cfg.accel_in_s2 = s->d.cycling ? CFG.accel_in_s2 : 108;
    cmd = vel_limit_to_range(cmd, s->L, 0, 132, s->d.cycling ? CFG.accel_in_s2 : 54);
    const float u = vel_ctrl_step(&s->c, cmd, s->e.vel_in_s, ret, pay, dt);
    if (u * prev < 0) s->rev++;
    const float drive = fabsf(u) > 25 ? (u - copysignf(25, u)) / 75 * (u < 0 ? s->in_top : s->out_top) : 0;
    for (int i = 0; i < 10; i++) {
        const float h = dt / 10;
        s->v += h * (drive - s->v) / s->lag;
        s->L += h * s->v;
        const float P = s->L + RIG; /* pendulum length */
        s->w += h * (-G / P * sinf(s->th) - 2 * s->v / P * s->w);
        s->th += h * s->w;
    }
    s->lo = fminf(s->lo, s->L);
    s->t += dt;
}

/* Swing size if the line stopped now, deg. */
static float amp(const sim_t *s)
{
    return DEG * acosf(cosf(s->th) - s->w * s->w * (s->L + RIG) / (2 * G));
}

/* When the payload is back at this side, one full swing from now. */
static double next_extreme(sim_t s)
{
    const double skip = s.t + 1; /* an early flick has this swing's extreme still ahead */
    for (float w = -1; !(w > 0 && s.w <= 0 && s.t > skip) && s.t < 100;) { w = s.w; tick(&s, 0, true, true); }
    return s.t;
}

/* Five cycles, one flick per full swing, each late_s after the extreme (negative: early). Returns the swing left. */
static float swing(float len, float start_deg, float lag, float in_top, float out_top, float late_s)
{
    sim_t s;
    sim_init(&s, len, start_deg, lag, in_top, out_top);
    printf("%5.1f in, winch %2.0f in / %2.0f out, lag %.2f s, flicks %+.1f s: %2.0f", len, in_top, out_top, lag, late_s, start_deg);
    double flick_at = fmaxf(late_s, 0); /* the first can't come before the release */
    const float T = 6.2831853f * sqrtf((len + RIG) / G);
    float ends = 0, stroke = 0;
    int flicks = 0;
    for (int n = 0; n < 5;) {
        const float w = s.w;
        const bool was = s.d.cycling;
        if (flick_at >= 0 && s.t >= flick_at) {
            CHECK(damp_flick(&s.d, G), "flick %d refused", flicks + 1);
            flicks++;
            flick_at = -1;
            s.lo = s.L;
            if (late_s < 0 && flicks < 5) flick_at = next_extreme(s) + late_s;
        }
        tick(&s, 0, true, true);
        if (was && !s.d.cycling) ends = s.d.t_s / T;
        stroke = fmaxf(stroke, len - s.lo);
        if (w > 0 && s.w <= 0 && s.th > 0) { /* back at the extreme of the flick */
            n++;
            printf(" %.1f", amp(&s));
            if (late_s >= 0) flick_at = s.t + late_s;
        }
        if (s.t > 40) { CHECK(0, "swing never came back"); break; }
    }
    const float a = amp(&s);
    for (int k = 0; k < 800; k++) tick(&s, 0, true, true);
    printf(" deg | retracts %.1f in, back at %.2f T, ends %+.2f in off\n", stroke, ends, s.L - len);
    CHECK(fabsf(s.L - len) <= .3f, "did not return to target");
    CHECK(!s.c.fault, "fault");
    return a;
}

int main(void)
{
    /* One cycle on a line that follows perfectly: when it moves, and that it stops. */
    damp_t d;
    damp_init(&d, &CFG);
    damp_capture(&d, 5);
    CHECK(!damp_flick(&d, G), "short line accepted");
    damp_capture(&d, 100);
    CHECK(!damp_flick(&d, 0), "zero g accepted");
    CHECK(damp_flick(&d, G), "refused");
    CHECK(!damp_flick(&d, G), "second flick accepted");
    const float dt = .001f;
    float L = 100, v = 0, first = 0, turn = 0;
    while (d.cycling && d.t_s < 10) {
        const float cmd = damp_step(&d, L, 30, true, true, dt), step = CFG.accel_in_s2 * dt, v0 = v;
        v += fmaxf(-step, fminf(step, cmd - v));
        L += v * dt;
        if (v < 0 && !first) first = d.t_s / d.period_s;
        if (v0 < 0 && v >= 0) turn = d.t_s / d.period_s;
        CHECK(L > 60 && L < 100.5f, "line at %f", L);
    }
    printf("ideal line: retract from %.3f T, turn at %.3f T, back at %.3f T\n", first, turn, d.t_s / d.period_s);
    CHECK(fabsf(first - .35f) < .005f && fabsf(turn - .62f) < .005f && fabsf(d.t_s / d.period_s - .88f) < .02f, "timing");
    CHECK(d.target_in == 100, "target moved"); /* the stick only counts again after the cycle */

    /* 108 in of swinging line, 45 deg. The simulator page says 14.0 for a perfect 30 in/s winch. */
    const float good = swing(108 - RIG, 45, .02f, 45, 45, 0);
    CHECK(fabsf(good - 14.0f) < 2, "far from the simulator");
    CHECK(swing(108 - RIG, 45, .05f, 30, 30, 0) < 22, "no damping");
    CHECK(swing(108 - RIG, 45, .05f, 20, 30, 0) < 28, "no damping");
    CHECK(swing(108 - RIG, 45, .05f, 15, 30, 0) < 32, "no damping");
    CHECK(swing(108 - RIG, 45, .05f, 15, 15, 0) < 32, "no damping"); /* slow both ways: must not creep */
    CHECK(swing(108 - RIG, 45, .05f, 30, 30, .1f) < 25, "no damping");
    CHECK(swing(108 - RIG, 45, .05f, 30, 30, .2f) < 30, "no damping");
    CHECK(swing(108 - RIG, 45, .05f, 30, 30, -.1f) < 25, "no damping");
    CHECK(swing(108 - RIG, 45, .05f, 30, 30, -.2f) < 30, "no damping");
    CHECK(swing(36, 20, .05f, 30, 30, 0) < 12, "no damping");
    CHECK(swing(130, 20, .05f, 30, 30, 0) < 12, "no damping"); /* near the 11 ft limit */

    sim_t s;
    sim_init(&s, 60, 0, .05f, 30, 30); /* hold is quiet, the stick moves the target, release stops it */
    for (int k = 0; k < 400; k++) tick(&s, 0, true, true);
    CHECK(s.L == 60 && s.rev == 0, "idle hold moved: %f", s.L);
    for (int k = 0; k < 200; k++) tick(&s, 18, true, true);
    s.rev = 0;
    for (int k = 0; k < 1000; k++) tick(&s, 0, true, true);
    printf("stick 18 in/s for 1 s: 60 -> %.2f in, target %.2f, %d reversals after release\n", s.L, s.d.target_in, s.rev);
    CHECK(fabsf(s.L - s.d.target_in) <= .3f && s.L > 70 && s.L < 85 && s.rev <= 4, "stick");

    sim_init(&s, 60, 0, .05f, 30, 30); /* pay-out blocked: nothing builds up behind the ratchet */
    for (int k = 0; k < 400; k++) tick(&s, 36, true, false);
    CHECK(s.L <= 60 && s.d.target_in <= s.L + 1e-3f && !s.c.fault, "blocked: L %f target %f", s.L, s.d.target_in);
    for (int k = 0; k < 400; k++) tick(&s, 0, true, true);
    CHECK(fabsf(s.L - 60) < .3f, "lurched to %f on unlock", s.L);

    sim_init(&s, 131, 0, .05f, 30, 30); /* limits */
    for (int k = 0; k < 1000; k++) tick(&s, 36, true, true);
    CHECK(s.L < 132.3f, "past the limit: %f", s.L);

    sim_init(&s, 60, 0, .05f, 30, 30); /* endstop pressed during the retract: stop there, still come back */
    CHECK(damp_flick(&s.d, G), "refused");
    for (int k = 0; k < 1000; k++) tick(&s, 0, s.L > 55, true);
    CHECK(s.lo > 53 && fabsf(s.L - 60) < .3f && !s.c.fault, "endstop: shortest %f, now %f", s.lo, s.L);

    damp_capture(&s.d, 0); /* zeroed at length: target follows, no run-off */
    CHECK(damp_step(&s.d, 0, 0, true, true, .005f) == 0, "moved after zero");

    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
