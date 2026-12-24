/*
 * mode_select.c - see mode_select.h.
 */
#include "mode_select.h"

#include <string.h>

/* Six buttons spread evenly over the channel, 988..2012 us. */
#define FIRST_US 988
#define STEP_US  205
#define TOL_US   60

void mode_select_init(mode_select_t *m, const mode_select_cfg_t *cfg)
{
    memset(m, 0, sizeof(*m));
    m->cfg = *cfg;
}

int mode_select_button(int us)
{
    for (int b = 1; b <= 6; b++) {
        const int off = us - (FIRST_US + (b - 1) * STEP_US);
        if (off >= -TOL_US && off <= TOL_US) {
            return b;
        }
    }
    return 0;
}

static void cancel_bump(mode_select_t *m)
{
    if (m->bump_left > 0) {
        m->bump_left = 0;
        m->bump_due = true; /* cut short: do it again */
    }
}

void mode_select_step(mode_select_t *m, int us, bool armed, bool length_ok, float dt_s)
{
    m->zero = false;
    m->bump = false;

    /* ---- which button ---- */
    const int b = mode_select_button(us);
    if (b != m->seen) {
        m->seen = b;
        m->seen_s = 0.0f;
    } else {
        m->seen_s += dt_s;
    }
    if (b != 0 && b != m->button && m->seen_s >= m->cfg.settle_s) {
        m->zero = b == 6 && m->button != 0; /* not if it was already on 6 at power-up */
        m->button = b;
        m->started = m->started || b == 1 || b == 6;
        if (b != 4 && b != 5) {
            m->picked = b;
        }
    }

    /* ---- which mode ---- */
    const int p = m->started ? m->picked : 0;
    m->mode = p == 6 ? MODE_ZERO : p == 3 && length_ok ? MODE_HOLD : p == 2 ? MODE_MANUAL : MODE_LOCKED;

    /* ---- ratchet, then bump ---- */
    const bool open = m->mode == MODE_MANUAL || m->mode == MODE_HOLD;
    if (!open) {
        m->bump_due = false;
        m->bump_left = 0;
    } else if (!m->ratchet_open) {
        m->bump_due = true;
        m->open_s = 0.0f;
    } else {
        m->open_s += dt_s;
    }
    m->ratchet_open = open;

    if (!armed) {
        cancel_bump(m);
    } else if (m->bump_due && m->open_s >= m->cfg.bump_delay_s) {
        m->bump_due = false;
        m->bump_left = m->cfg.bump_ticks;
    }
    if (m->bump_left > 0) {
        m->bump_left--;
        m->bump = true;
    }
    m->drive = armed && open && !m->bump_due && !m->bump;
}

void mode_select_link_lost(mode_select_t *m)
{
    cancel_bump(m);
    m->seen = 0;
    m->seen_s = 0.0f;
    m->zero = false;
    m->bump = false;
    m->drive = false;
}

const char *mode_name(winch_mode_t mode)
{
    static const char *const names[] = {"LOCKED", "MANUAL", "HOLD", "ZERO"};
    return names[mode];
}
