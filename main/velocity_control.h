/*
 * velocity_control.h - line speed estimator and closed-loop speed controller.
 *
 * Plain C, no hardware access: feed it a position and a time, get a motor
 * output in percent. The caller applies the output to the bridge.
 *
 * Sign convention everywhere: + = pay out (length increasing), - = retract.
 *
 * Loop:
 *   setpoint = commanded speed, slew-limited to accel_in_s2
 *   err      = setpoint - measured speed
 *   output   = kff * setpoint + kp * err + I,    I += ki * err * dt
 *
 * The integral of speed error is a position error, so with a zero setpoint
 * the I term behaves like a spring: it learns the torque needed to hold a
 * hanging load and keeps it still instead of letting it creep.
 *
 * Call everything from one task, at a fixed rate.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- Speed estimator ---------------- */

typedef struct {
    float tau_s;        /* low-pass time constant */
    bool primed;
    double last_pos_in;
    int64_t last_us;
    float vel_in_s;     /* filtered speed */
} vel_est_t;

void vel_est_init(vel_est_t *e, float tau_s);

/* Forget everything, speed = 0. Use when the position can't be trusted. */
void vel_est_reset(vel_est_t *e);

/* Position was redefined (counter zeroed): keep the speed, skip the jump. */
void vel_est_rebase(vel_est_t *e);

/* sample_us = when the position was sampled. Returns filtered speed, in/s. */
float vel_est_update(vel_est_t *e, double pos_in, int64_t sample_us);

/* ---------------- Speed controller ---------------- */

typedef struct {
    float kff;              /* % per in/s: about 100 / (line speed at full power) */
    float kp;               /* % per in/s of speed error */
    float ki;               /* % per inch of accumulated error */
    float i_max_pct;        /* clamp on the integral term */
    float accel_in_s2;      /* setpoint slew limit */
    /* Stall fault: output at +/-100 % for stall_ms while the line moves
     * slower than stall_in_s in the driven direction (or moves backwards).
     * Jammed line, slipping encoder pulley, wrong encoder sign, or too much load. */
    float stall_in_s;
    uint32_t stall_ms;
} vel_ctrl_config_t;

typedef struct {
    vel_ctrl_config_t cfg;
    float setpoint_in_s;    /* after the slew limit */
    float i_pct;
    float out_pct;
    float stall_s;          /* time spent pinned without moving */
    bool fault;             /* latched until vel_ctrl_reset() */
} vel_ctrl_t;

void vel_ctrl_init(vel_ctrl_t *c, const vel_ctrl_config_t *cfg);

/* Clear setpoint, integral and fault. */
void vel_ctrl_reset(vel_ctrl_t *c);

/*
 * One step. can_retract / can_payout = false blocks that direction (endstop,
 * lock): the setpoint and output are held at zero or the other way, and the
 * integral can't wind up against the block.
 * Returns the output in %, -100..+100. Always 0 while faulted.
 */
float vel_ctrl_step(vel_ctrl_t *c, float cmd_in_s, float vel_in_s, bool can_retract,
                    bool can_payout, float dt_s);

/*
 * Limit a speed command so the line can stop inside min_in..max_in at
 * decel_in_s2. Moving back into range is never limited.
 */
float vel_limit_to_range(float cmd_in_s, double pos_in, double min_in, double max_in,
                         float decel_in_s2);

#ifdef __cplusplus
}
#endif
