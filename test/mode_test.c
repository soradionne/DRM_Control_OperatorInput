/*
 * mode_test.c - desktop test for the six-button selector and the ratchet bump.
 *
 *   cl /nologo /W3 /I main test\mode_test.c main\mode_select.c
 */
#include <stdio.h>

#include "mode_select.h"

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static const mode_select_cfg_t CFG = {.10f, .15f, 2};
static mode_select_t m;
static bool armed, len_ok;
static int bumps, zeros, first_bump, bad; /* counted by run() */

/* Hold a button for some 5 ms steps. */
static void run(int button, int steps)
{
    bumps = zeros = 0;
    first_bump = -1;
    for (int i = 0; i < steps; i++) {
        mode_select_step(&m, 988 + (button - 1) * 205, armed, len_ok, .005f);
        if (m.bump && first_bump < 0) first_bump = i;
        bumps += m.bump;
        zeros += m.zero;
        bad += (m.bump || m.drive) && (!armed || !m.ratchet_open);
        bad += m.bump && m.drive;
    }
}

static void boot(int button, bool arm, bool length)
{
    mode_select_init(&m, &CFG);
    armed = arm;
    len_ok = length;
    run(button, 100);
}

int main(void)
{
    /* channel values: exact, CRSF 1000..2000 style, and in between */
    for (int b = 1; b <= 6; b++) {
        CHECK(mode_select_button(988 + (b - 1) * 205) == b);
        CHECK(mode_select_button(1000 + (b - 1) * 200) == b);
    }
    CHECK(mode_select_button(1090) == 0 && mode_select_button(1500) == 0);

    /* power-up never opens the ratchet, bumps or zeroes by itself */
    for (int b = 1; b <= 6; b++) {
        boot(b, true, true);
        CHECK(!m.ratchet_open && bumps == 0 && zeros == 0 && !m.drive);
    }

    /* locked -> open bumps once, after the servo delay, for each way there is */
    const int from[] = {1, 6}, to[] = {2, 3};
    for (int f = 0; f < 2; f++) {
        for (int t = 0; t < 2; t++) {
            boot(1, true, true);
            run(from[f], 100);
            run(to[t], 100);
            CHECK(m.mode == (to[t] == 2 ? MODE_MANUAL : MODE_HOLD));
            CHECK(bumps == 2 && first_bump >= 49 && first_bump <= 52 && m.drive);
            run(to[t], 400);
            CHECK(bumps == 0);
        }
    }

    /* open -> open and the spare buttons don't bump */
    run(2, 100);
    CHECK(m.mode == MODE_MANUAL && bumps == 0 && m.drive);
    run(3, 100);
    CHECK(m.mode == MODE_HOLD && bumps == 0);
    run(4, 100);
    run(5, 100);
    CHECK(m.mode == MODE_HOLD && bumps == 0 && m.drive);
    run(1, 100); /* and again after re-locking */
    CHECK(!m.ratchet_open && !m.drive);
    run(3, 100);
    CHECK(bumps == 2);

    /* a spare picked while locked stays locked */
    run(1, 100);
    run(4, 100);
    CHECK(m.mode == MODE_LOCKED && !m.ratchet_open);

    /* opened disarmed: bump waits for arming, comes once */
    armed = false;
    run(2, 200);
    CHECK(m.ratchet_open && bumps == 0 && !m.drive);
    armed = true;
    run(2, 100);
    CHECK(bumps == 2 && first_bump == 0 && m.drive);
    armed = false;
    run(2, 20);
    armed = true;
    run(2, 100);
    CHECK(bumps == 0 && m.drive); /* re-arming with the ratchet still open */

    /* disarmed in the middle of a bump: it is repeated */
    run(1, 100);
    for (int i = 0; i < 200 && !m.bump; i++) run(3, 1);
    CHECK(m.bump);
    armed = false;
    run(3, 20);
    CHECK(bumps == 0);
    armed = true;
    run(3, 100);
    CHECK(bumps == 2);

    /* re-locked before the bump: cancelled */
    run(1, 100);
    run(3, 30);
    run(1, 100);
    CHECK(bumps == 0 && !m.ratchet_open);

    /* zero: once per press */
    run(6, 400);
    CHECK(zeros == 1 && m.mode == MODE_ZERO && !m.ratchet_open);
    run(1, 100);
    run(6, 100);
    CHECK(zeros == 1);

    /* HOLD needs a length, and locks when it is lost. MANUAL doesn't care */
    len_ok = false;
    run(3, 100);
    CHECK(m.mode == MODE_LOCKED && bumps == 0);
    run(2, 100);
    CHECK(m.mode == MODE_MANUAL && bumps == 2);
    len_ok = true;
    run(3, 100);
    CHECK(m.mode == MODE_HOLD && bumps == 0);
    len_ok = false;
    run(3, 2);
    CHECK(m.mode == MODE_LOCKED && !m.ratchet_open && !m.drive);

    /* glitches shorter than the settle time change nothing */
    len_ok = true;
    run(3, 100);
    run(6, 10);
    CHECK(m.mode == MODE_HOLD && zeros == 0);
    run(3, 100);
    CHECK(bumps == 0);

    /* link loss: ratchet stays open, no second bump on reconnect */
    mode_select_link_lost(&m);
    CHECK(m.ratchet_open && !m.drive && !m.bump);
    run(3, 100);
    CHECK(m.mode == MODE_HOLD && bumps == 0 && m.drive);

    CHECK(bad == 0); /* never powered while disarmed or locked */
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
