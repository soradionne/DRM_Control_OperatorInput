/*
 * damp_test.c - desktop test: the real damp_control.c + velocity_control.c
 * driving a simulated winch (assumed numbers, not measured) and pendulum.
 *
 *   cl /nologo /W3 /I main test\damp_test.c main\damp_control.c main\velocity_control.c
 */
#include <math.h>
#include <stdio.h>

#include "damp_control.h"
#include "velocity_control.h"

#define G 386.09f
#define DEG 57.29578f
#define WINCH_TOP 30.0f /* in/s, from the logs */
#define RIG 7.09f       /* in, swings but is not counted */
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)

static damp_cfg_t CFG = {100, 4, 24, .10f, .25f, 6, 0, 132, .5f * G, 18, 12, RIG};

/* follow: how much of the commanded speed the line really does */
static void shape(float len, float accel, float frac, float vmax, float follow)
{
    damp_cfg_t c = CFG;
    c.accel_in_s2 = accel;
    c.stroke_want_in = frac * (len + RIG);
    c.max_in_s = vmax;
    damp_t d;
    damp_init(&d, &c);
    damp_capture(&d, len);
    CHECK(damp_flick(&d, len, G), "refused");
    CHECK(!damp_flick(&d, len, G), "second flick accepted");
    const float dt = 1e-4f, T = d.period_s;
    float in = 0, out = 0, in_start = 0, out_end = 0, in_mid = 0, out_mid = 0, phase = 0, line = len, peak = 0, last = 0, amax = 0;
    int n = 0;
    while (d.cycling && n++ < 100000) {
        const float v = damp_step(&d, line, 36, true, true, dt);
        if (!d.cycling) break;
        phase += sqrtf(G / (line + RIG)) * dt; /* where the swing is, for the line as it really moves */
        line += v * dt * follow;
        if (v < 0) { in -= v * dt; in_mid -= v * dt * phase; if (!in_start) in_start = d.t_s; }
        if (v > 0) { out += v * dt; out_end = d.t_s; out_mid += v * dt * phase; peak = fmaxf(peak, v); }
        amax = fmaxf(amax, fabsf(v - last) / dt);
        last = v;
    }
    printf("L=%5.1f a=%3.0f want %4.1f%%: T=%.2f move=%.3f (T/4=%.3f) stroke=%.2f peak=%.0f in/s%s\n", len, accel,
           frac * 100, T, d.move_s, T / 4, d.stroke_in, peak, d.stroke_cut ? " CUT" : "");
    CHECK(fabsf(in - d.stroke_in) < .02f * d.stroke_in, "in %f stroke %f", in, d.stroke_in);
    CHECK(fabsf(in - out) < .02f * d.stroke_in, "in %f out %f", in, out);
    CHECK(out_end <= in_start, "moves overlap");
    CHECK(fabsf(out_mid / out - 1.5708f) < .02f, "pay-out centered on phase %f", out_mid / out);
    CHECK(fabsf(in_mid / in - 3.1416f) < .02f, "reel-in centered on phase %f", in_mid / in);
    CHECK(peak <= vmax * 1.0001f, "speed %f", peak);
    CHECK(d.move_s <= T / 4 + 1e-5f, "longer than T/4");
    CHECK(fabsf(T - 6.2831853f * sqrtf((len + RIG) / G)) < 1e-3f, "period %f ignores the rigging", T);
    CHECK(amax < accel * 1.05f, "accel %f", amax);
    CHECK(d.stroke_cut || fabsf(d.stroke_in - fminf(frac * (len + RIG), c.max_in - len)) < 1e-3f, "stroke not reached");
    CHECK(fabsf(d.target_in - len) < .01f, "target moved"); /* the stick only counts again after the cycle */
}

typedef struct { float L, v, th, w, lag, bias; damp_t d; vel_ctrl_t c; vel_est_t e; double t; int rev; float lo; } sim_t;

static void sim_init(sim_t *s, float len, float amp_deg, float lag)
{
    const vel_ctrl_config_t vc = {2.5f, 2, 20, 100, 108, 1, 500};
    *s = (sim_t){.L = len, .th = amp_deg / DEG, .lag = lag, .lo = len};
    damp_init(&s->d, &CFG);
    damp_capture(&s->d, len);
    vel_ctrl_init(&s->c, &vc);
    vel_est_init(&s->e, .02f);
}

/* 5 ms: same sequence as app_main. Winch: 25 % breakaway, WINCH_TOP flat out, first-order lag. */
static void tick(sim_t *s, float stick, bool ret, bool pay)
{
    const float dt = .005f, prev = s->c.out_pct;
    vel_est_update(&s->e, s->L, (int64_t)(s->t * 1e6) + 1);
    float cmd = damp_step(&s->d, s->L, stick, ret, pay, dt);
    s->c.cfg.accel_in_s2 = s->d.cycling ? 2 * CFG.accel_in_s2 : 108;
    cmd = vel_limit_to_range(cmd, s->L, 0, 132, s->d.cycling ? CFG.accel_in_s2 : 54);
    const float u = vel_ctrl_step(&s->c, cmd, s->e.vel_in_s, ret, pay, dt);
    if (u * prev < 0) s->rev++;
    const float drive = fabsf(u) > 25 ? (u - copysignf(25, u)) / 75 * WINCH_TOP : 0;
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

static float amp(const sim_t *s) { return DEG * sqrtf(s->th * s->th + s->w * s->w * (s->L + RIG) / G); }

static void swing(float len, float lag, float vmax, float below_deg)
{
    sim_t s;
    CFG.max_in_s = vmax;
    sim_init(&s, len, 20, lag);
    CFG.max_in_s = 100;
    printf("L=%5.1f lag %.2f s, max %3.0f in/s, flick at every extreme: 20", len, lag, vmax);
    float prev_w = -1;
    int flicks = 0;
    CHECK(damp_flick(&s.d, s.L, G), "refused");
    for (int k = 0; k < 3000 && flicks < 6; k++) {
        tick(&s, 0, true, true);
        if (s.w * prev_w < 0) {
            flicks++;
            printf(" %.1f", amp(&s));
            damp_flick(&s.d, s.L, G);
        }
        prev_w = s.w;
    }
    const float a = amp(&s);
    for (int k = 0; k < 600; k++) tick(&s, 0, true, true);
    printf(" deg | shortest %.1f in below target, ends %.2f in off\n", len - s.lo, s.L - len);
    CHECK(a < below_deg, "no damping");
    CHECK(fabsf(s.L - len) <= .3f, "did not return to target");
}

int main(void)
{
    const float lens[] = {12, 36, 72, 100, 120};
    for (int i = 0; i < 5; i++) { shape(lens[i], 250, .10f, 100, 1); shape(lens[i], 250, .25f, 100, 1); shape(lens[i], 60, .10f, 100, 1); shape(lens[i], 270, .25f, 30, 1); shape(lens[i], 270, .05f, 12, 1); shape(lens[i], 135, .25f, 30, 1); shape(lens[i], 135, .25f, 30, .5f); }

    damp_t d;
    damp_init(&d, &CFG);
    CHECK(!damp_flick(&d, 5, G), "short line accepted");
    CHECK(!damp_flick(&d, 40, 0), "zero g accepted");
    damp_capture(&d, 40); /* a flick is kept during the reel-in only, and gives one more cycle */
    CHECK(damp_flick(&d, 40, G), "refused");
    float out = 0, in = 0;
    bool early = false, kept = false, twice = false;
    for (int k = 0; k < 4000; k++) {
        const float v = damp_step(&d, 40, 0, true, true, .001f);
        out += v > 0 ? v * .001f : 0;
        in -= v < 0 ? v * .001f : 0;
        if (v > 5 && !kept) early |= damp_flick(&d, 40, G);
        if (v < -5 && !kept) { kept = damp_flick(&d, 45, G); twice = damp_flick(&d, 45, G); }
    }
    CHECK(!early && kept && !twice, "repeat flick: early %d kept %d twice %d", early, kept, twice);
    CHECK(!d.cycling && fabsf(out - 2 * d.stroke_in) < .5f && fabsf(in - 2 * d.stroke_in) < .5f, "two cycles: out %f in %f", out, in);
    CHECK(!damp_flick(&d, 132, G), "accepted with no line left to pay out");

    for (int i = 0; i < 2; i++) { swing(i ? 120.f : 36.f, .02f, 100, 17); swing(i ? 120.f : 36.f, .05f, 100, 17); swing(i ? 120.f : 36.f, .10f, 100, 17);
        swing(i ? 120.f : 36.f, .05f, 30, 17); }

    sim_t s;
    sim_init(&s, 60, 0, .05f); /* hold is quiet, the stick moves the target, release stops it */
    for (int k = 0; k < 400; k++) tick(&s, 0, true, true);
    CHECK(s.L == 60 && s.rev == 0, "idle hold moved: %f", s.L);
    for (int k = 0; k < 200; k++) tick(&s, 18, true, true);
    s.rev = 0;
    for (int k = 0; k < 1000; k++) tick(&s, 0, true, true);
    printf("stick 18 in/s for 1 s: 60 -> %.2f in, target %.2f, %d reversals after release\n", s.L, s.d.target_in, s.rev);
    CHECK(fabsf(s.L - s.d.target_in) <= .3f && s.L > 70 && s.L < 85 && s.rev <= 4, "stick");

    sim_init(&s, 60, 0, .05f); /* pay-out blocked: nothing builds up behind the ratchet */
    for (int k = 0; k < 400; k++) tick(&s, 36, true, false);
    CHECK(s.L <= 60 && s.d.target_in <= s.L + 1e-3f && !s.c.fault, "blocked: L %f target %f", s.L, s.d.target_in);
    for (int k = 0; k < 400; k++) tick(&s, 0, true, true);
    CHECK(fabsf(s.L - 60) < .3f, "lurched to %f on unlock", s.L);

    sim_init(&s, 131, 0, .05f); /* limits */
    for (int k = 0; k < 1000; k++) tick(&s, 36, true, true);
    CHECK(s.L < 132.3f, "past the limit: %f", s.L);

    damp_capture(&s.d, 0); /* zeroed at length: target follows, no run-off */
    CHECK(damp_step(&s.d, 0, 0, true, true, .005f) == 0, "moved after zero");

    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
