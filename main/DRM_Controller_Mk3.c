/*
 * DRM_Controller_Mk3.c - CRSF -> IBT-2 towline winch + AS5600 line counter
 * ESP32-C5, ESP-IDF v6.1
 *
 * Forward = retract (reel in, toward the endstop), reverse = pay out.
 *
 * RADIO: one stick, the six-button selector and two switches. EdgeTX channel
 * numbers, which are one higher than the field names in this file:
 *   CH4   stick       high = reel in, low = pay out, center = stop
 *   CH5   arm         below 1700 us the motor is off, always
 *   CH11  damp flick  spring-loaded switch
 *   CH13  selector    the six buttons (mode_select.c)
 *
 *   button 1  LOCKED  ratchet locked, motor off
 *   button 2  MANUAL  ratchet open, stick = motor power. Works without the encoder
 *   button 3  HOLD    ratchet open, stick = line speed, centered = hold the length.
 *                     Needs a valid line length, otherwise the ratchet locks
 *   button 4, 5       spare, the mode stays as it was
 *   button 6  ZERO    ratchet locked, motor off, line length = 0. Line fully in first
 *
 * Whenever the ratchet goes from locked to open, the motor bumps: full power in
 * for BUMP_MS, ignoring the endstop, to unload the ratchet. Only while armed. If
 * the ratchet was opened disarmed, the bump comes on arming.
 * After power-up the winch stays LOCKED until button 1 or 6 has been selected.
 * After any mode change, arming or bump the stick must be centered once.
 *
 * HOLD mode (damp_control.c picks the line speed, velocity_control.c sets the PWM):
 *   target = line length when the mode starts running, so it never runs off
 *   the stick moves the target at up to WINCH_MAX_IN_S
 *   slows down and stops at 0 and VEL_LEN_MAX_IN (11 ft)
 *   damp flick at the EXTREME of the swing -> one damping cycle:
 *            pay out as the payload passes the bottom (timed from the
 *            measured length), reel back in at
 *            the other extreme, then hold the same target. A flick at that other
 *            extreme starts the next cycle, so up to one flick per extreme.
 *            The line gets LONGER than the target by the stroke in between.
 *            DAMP_STROKE_IN if it fits in T/4, at DAMP_ACCEL_IN_S2.
 *   a flick is ignored while the endstop is pressed or the line is still paying out
 *   endstop or stall during a cycle -> cycle cancelled, hold there
 *
 * All modes:
 *   endstop pressed           -> no reeling in (except the bump)
 *   no frame for FAILSAFE_MS  -> brake, the lock servo holds its last position
 *
 * Line length: counts * CAL_INCHES / (CAL_REVS * 4096), 0 = fully in after a
 * zero. The log prints it at 5 Hz.
 *
 * Channel names are crsf_channels_t fields, which count from 0. So field
 * ch3 is the 4th channel in the frame (CH4 in EdgeTX numbering). This file
 * keeps the same field convention as the C3 version.
 *
 * The AS5600 runs at 1 kHz. If it's missing, MANUAL mode still works.
 */
#include <inttypes.h>
#include <stdio.h>

#include "as5600.h"
#include "CrsfDecoder.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2c.h"
#include "ibt2.h"
#include "mode_select.h"
#include "ServoDriver.h"
#include "velocity_control.h"
#include "damp_control.h"
#include "swing_link.h"

/* --- pins: ESP32-C5 board --- */
#define PIN_I2C_SDA     GPIO_NUM_12
#define PIN_I2C_SCL     GPIO_NUM_11
#define PIN_CRSF_TX     GPIO_NUM_6  /* to receiver RX */
#define PIN_CRSF_RX     GPIO_NUM_7  /* from receiver TX */
#define PIN_MOTOR_EN    GPIO_NUM_8  /* R_EN + L_EN tied */
#define PIN_MOTOR_L     GPIO_NUM_9  /* LPWM */
#define PIN_MOTOR_R     GPIO_NUM_10 /* RPWM */
#define PIN_ENDSTOP     GPIO_NUM_5  /* switch to GND, low = pressed */
#define PIN_LOCK_SERVO  GPIO_NUM_0

/* --- LEDC: motor = timer 0 + ch 0/1, lock servo = timer 1 + ch 2 --- */
#define LOCK_SERVO_CH   LEDC_CHANNEL_2

/* Lock servo positions */
#define RATCHET_LOCKED_US 1245
#define RATCHET_OPEN_US   1755

/* --- channels (crsf_channels_t fields) --- */
#define CH_THROTTLE(c)  ((c).ch3)
#define CH_ARM(c)       ((c).ch4)
#define CH_DAMP(c)      ((c).ch10)  /* rising edge at the swing extreme starts a damping cycle */
#define CH_SELECT(c)    ((c).ch12)  /* six-button selector, see the top of the file */

/* --- control --- */
#define STICK_CENTER_US  1500
#define DEADBAND_LO      1400
#define DEADBAND_HI      1600
#define STICK_SPAN       400        /* 1600->2000 and 1400->1000 */
#define ARM_THRESHOLD    1700       /* arm at or above this */
#define DAMP_THRESHOLD   1700       /* rising past this starts a damping cycle */
#define BUMP_MS          10
#define BUMP_DELAY_S     0.15f      /* ratchet servo travel before the bump: a guess, tune it */
#define SELECT_SETTLE_S  0.10f      /* a selector button counts once steady this long */
#define FWD_LIMIT_PCT    100
#define REV_LIMIT_PCT    100
#define FAILSAFE_MS      100
#define MOTOR_PWM_HZ     3500
#define CTRL_PERIOD_MS   5          /* control loop: 200 Hz */
#define CTRL_TASK_PRIO   8          /* above logging, below CRSF and encoder */

/* Fastest line speed any mode commands: what the winch reached in the logs.
 * MANUAL mode and bump are raw power, so this does not limit them. */
#define WINCH_MAX_IN_S   30.0f

/* --- line speed control --- */
#define VEL_MAX_IN_S     WINCH_MAX_IN_S /* line speed at full stick */
#define VEL_ACCEL_IN_S2  108.0f     /* setpoint ramp */
#define VEL_LEN_MIN_IN   0.0
#define VEL_LEN_MAX_IN   132.0      /* 11 ft */
#define VEL_DECEL_IN_S2  54.0f      /* slow-down before the length limits */
#define VEL_FILTER_S     0.02f      /* speed measurement low-pass */
/* Gains. Kff: 100 / (vel= in the log at full power in MANUAL mode). */
#define VEL_KFF          2.5f       /* % output per in/s. Estimate from the 30 in/s top speed, to be checked in logs */
#define VEL_KP           2.0f       /* % per in/s of speed error */
#define VEL_KI           20.0f      /* % per inch the line has fallen behind */

/* --- hold mode (position hold + operator-triggered swing damping) --- */
#define HOLD_KP           4.0f       /* in/s per inch away from the target */
#define HOLD_MAX_IN_S     24.0f      /* fastest correction, if WINCH_MAX_IN_S allows it */
#define HOLD_TOL_IN       0.10f      /* this close: stop correcting, just hold */
#define HOLD_RESUME_IN    0.25f      /* this far off: correct again */
#define HOLD_LEASH_IN     6.0f       /* the stick can't run the target further ahead than this */
#define DAMP_ACCEL_IN_S2  (0.5f * 386.09f) /* max line acceleration of a damping stroke: 0.5 g */
#define RIGGING_IN        7.09f      /* towline outside when zeroed: 18 cm of rigging */
#define DAMP_STROKE_IN    18.0f      /* line paid out and reeled back in: 1.5 ft. Less if that does
                                      * not fit in T/4 at DAMP_ACCEL and WINCH_MAX */
#define DAMP_MIN_LEN_IN   12.0f      /* ignore flicks with less line out than this */
/* TODO: replace with the G the payload actually feels (turns shorten the period).
 * It is only read at the flick, so a measured value can go straight in its place. */
#define DAMP_G_IN_S2      386.09f    /* 1 g */
_Static_assert(DAMP_ACCEL_IN_S2 < DAMP_G_IN_S2, "the line goes slack above 1 g");

/* --- encoder --- */
#define ENCODER_PERIOD_US 1000      /* 1 kHz */
#define REPORT_MS         200

/*
 * Line length calibration, measured: CAL_REVS turns of the idler pulley
 * pass CAL_INCHES of towline. 10 rev = 12.9 in -> 1.29 in/rev.
 * Re-measure over a longer pull for better accuracy; only these two numbers change.
 */
#define CAL_REVS          10.0
#define CAL_INCHES        12.9
#define INCHES_PER_COUNT  (CAL_INCHES / (CAL_REVS * AS5600_COUNTS_PER_REV))

/* Set to true if the length goes negative while paying line out. */
#define ENC_INVERT        false

static const char *TAG = "main";

static ibt2_t s_motor;
static servo_driver_t s_servos = {
    .timer = LEDC_TIMER_1,
    .speed_mode = LEDC_LOW_SPEED_MODE,
    .freq_hz = 50,
    .resolution = LEDC_TIMER_14_BIT, /* ~1.2 us steps */
};
static i2cbus_t s_bus;
static as5600_t s_enc;
static bool s_enc_ok;
static TaskHandle_t s_enc_task;

/* Last motor command, for the log only: -100..100 %, + = forward. */
static volatile int s_cmd_pct;
static volatile bool s_armed;
static volatile bool s_link_ok;
static volatile int s_lock_us; /* last lock servo pulse, 0 = none sent yet */

static volatile float s_vel_in_s;    /* measured line speed, + = out */
static volatile winch_mode_t s_mode;
static volatile int s_select_us; /* selector channel, for the log */
static volatile float s_vel_sp_in_s; /* speed setpoint after the ramp */
static volatile float s_vel_i_pct;
static volatile bool s_vel_fault;

static volatile float s_hold_target_in;
static volatile bool s_damping;      /* damping cycle running */

/* CRSF raw 11-bit (172..1811) -> microseconds (~988..2012), 992 == 1500 us */
static inline int crsf_to_us(unsigned raw)
{
    return 1500 + (((int)raw - 992) * 5) / 8;
}

/* Map 0..STICK_SPAN of stick travel to 0..max duty, clamped */
static inline uint32_t stick_to_duty(int travel, uint32_t max)
{
    uint32_t d = (uint32_t)travel * max / STICK_SPAN;
    return d > max ? max : d;
}

/* Stick to line speed, + = pay out (stick low), 0 inside the deadband. */
static float stick_to_speed(int throttle)
{
    int travel = 0;
    if (throttle < DEADBAND_LO) {
        travel = DEADBAND_LO - throttle;
    } else if (throttle > DEADBAND_HI) {
        travel = DEADBAND_HI - throttle;
    }
    if (travel > STICK_SPAN) {
        travel = STICK_SPAN;
    } else if (travel < -STICK_SPAN) {
        travel = -STICK_SPAN;
    }
    return VEL_MAX_IN_S * (float)travel / STICK_SPAN;
}

static inline bool endstop_pressed(void)
{
    return gpio_get_level(PIN_ENDSTOP) == 0;
}

/* ------------------------------------------------------------------ */
/* Motor helpers: drive the bridge and remember the command for logs   */
/* ------------------------------------------------------------------ */

static void motor_brake(void)
{
    ibt2_brake(&s_motor);
    s_cmd_pct = 0;
}

static void motor_drive(ibt2_dir_t dir, uint32_t duty)
{
    ibt2_set_duty(&s_motor, dir, duty);
    int pct = (int)(duty * 100 / ibt2_duty_max(&s_motor));
    s_cmd_pct = (dir == IBT2_DIR_FORWARD) ? pct : -pct;
}

/* ------------------------------------------------------------------ */
/* Encoder: 1 kHz sampling, 5 Hz report                                */
/* ------------------------------------------------------------------ */

static void enc_timer_cb(void *arg)
{
    xTaskNotifyGive(s_enc_task);
}

static void encoder_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        as5600_update(&s_enc); /* errors are counted in the state struct */
    }
}

static void report_task(void *arg)
{
    for (;;) {
        if (s_enc_ok) {
            as5600_state_t st;
            as5600_get_state(&s_enc, &st);
            i2cbus_stats_t bs;
            i2cbus_get_stats(&s_bus, &bs);
            const double len_in = (double)st.count * INCHES_PER_COUNT;
            char mode[72];
            if (s_mode == MODE_HOLD) {
                snprintf(mode, sizeof(mode), "HOLD tgt=%.1f sp=%+.1f i=%+.0f%%%s%s", (double)s_hold_target_in,
                         (double)s_vel_sp_in_s, (double)s_vel_i_pct, s_damping ? " DAMPING" : "",
                         s_vel_fault ? " FAULT" : "");
            } else {
                snprintf(mode, sizeof(mode), "%s", mode_name(s_mode));
            }
            ESP_LOGI(TAG,
                     "link=%d arm=%d sel=%d %s cmd=%+4d%% es=%d lock=%d | vel=%+.1f in/s "
                     "len=%.2f in (%.2f ft)%s | "
                     "count=%" PRId64 " (%.2f rev) "
                     "st=0x%02x err=%" PRIu32 " ovs=%" PRIu32 " lost=%" PRIu32 " | bus err=%" PRIu32
                     " rst=%" PRIu32,
                     s_link_ok, s_armed, s_select_us, mode, s_cmd_pct, endstop_pressed(), s_lock_us,
                     (double)s_vel_in_s, len_in, len_in / 12.0, st.valid ? "" : " INVALID", st.count,
                     (double)st.count / AS5600_COUNTS_PER_REV, st.status, st.read_errors,
                     st.overspeed_events, st.sync_losses, bs.errors, bs.bus_resets);
        } else {
            ESP_LOGI(TAG, "link=%d arm=%d sel=%d %s cmd=%+4d%% es=%d lock=%d | encoder offline", s_link_ok,
                     s_armed, s_select_us, mode_name(s_mode), s_cmd_pct, endstop_pressed(), s_lock_us);
        }
        vTaskDelay(pdMS_TO_TICKS(REPORT_MS));
    }
}

static void encoder_start(void)
{
    i2cbus_config_t bc = I2CBUS_CONFIG_DEFAULT(PIN_I2C_SDA, PIN_I2C_SCL);
    if (i2cbus_init(&s_bus, &bc) != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed: encoder disabled");
        return;
    }
    i2cbus_scan(&s_bus);

    as5600_config_t ec = AS5600_CONFIG_DEFAULT();
    ec.invert = ENC_INVERT;
    esp_err_t err = as5600_init(&s_enc, &s_bus, &ec);
    if (err == ESP_ERR_NOT_FOUND) {
        ESP_LOGE(TAG, "AS5600 not on bus: encoder disabled");
        return;
    }
    if (err != ESP_OK) {
        /* E.g. no magnet yet: device is added, update() picks it up later. */
        ESP_LOGW(TAG, "AS5600 init: %s (continuing)", esp_err_to_name(err));
    }

    xTaskCreate(encoder_task, "enc", 3072, NULL, configMAX_PRIORITIES - 2, &s_enc_task);

    const esp_timer_create_args_t ta = {.callback = enc_timer_cb, .name = "enc"};
    esp_timer_handle_t t;
    ESP_ERROR_CHECK(esp_timer_create(&ta, &t));
    ESP_ERROR_CHECK(esp_timer_start_periodic(t, ENCODER_PERIOD_US));
    s_enc_ok = true;
}

/* ------------------------------------------------------------------ */
/* Setup                                                               */
/* ------------------------------------------------------------------ */

static void motor_start(void)
{
    /* First thing at boot: bridge enabled and braked, so the spool can't free-wheel. */
    const ibt2_config_t mcfg = {
        .en_gpio = PIN_MOTOR_EN,
        .l_pwm_gpio = PIN_MOTOR_L,
        .r_pwm_gpio = PIN_MOTOR_R,
        .timer = LEDC_TIMER_0,
        .l_channel = LEDC_CHANNEL_0,
        .r_channel = LEDC_CHANNEL_1,
        .freq_hz = MOTOR_PWM_HZ,
        /* resolution and clock left 0 -> 10 bit, auto */
    };
    ESP_ERROR_CHECK(ibt2_init(&s_motor, &mcfg));
}

static void servo_start(void)
{
    /* Channel starts at duty 0: no pulses (servo limp) until the first CRSF frame. */
    ESP_ERROR_CHECK(servo_driver_init(&s_servos));
    ESP_ERROR_CHECK(servo_attach(&s_servos, PIN_LOCK_SERVO, LOCK_SERVO_CH));
}

static void crsf_start(void)
{
    const uart_config_t ucfg = {
        .baud_rate = CRSF_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(CRSF_PORT, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(CRSF_PORT, PIN_CRSF_TX, PIN_CRSF_RX, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(CRSF_PORT, 256, 0, 0, NULL, 0));

    /* Length 1 is required for xQueueOverwrite() in the decoder */
    ChannelQueue = xQueueCreate(1, sizeof(crsf_channels_t));
    LinkStatusQueue = xQueueCreate(1, sizeof(crsf_link_status_t));

    xTaskCreate(crsf_capture_task, "crsf_rx", 4096, NULL, 10, NULL);
}

static void endstop_start(void)
{
    const gpio_config_t es = {
        .pin_bit_mask = 1ULL << PIN_ENDSTOP,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&es));
}

/* ------------------------------------------------------------------ */
/* Control loop (runs in app_main at a fixed CTRL_PERIOD_MS)           */
/* ------------------------------------------------------------------ */

/* Signed output in %, + = forward (retract), 0 = brake. */
static void motor_apply(float pct)
{
    const uint32_t full = ibt2_duty_max(&s_motor);
    const uint32_t duty = (uint32_t)((pct < 0.0f ? -pct : pct) * (float)full / 100.0f);
    if (duty == 0) {
        motor_brake();
    } else {
        motor_drive(pct > 0.0f ? IBT2_DIR_FORWARD : IBT2_DIR_REVERSE, duty);
    }
}

/* MANUAL mode: stick straight to power, same sign as motor_apply(). */
static float manual_output(int throttle, bool endstop)
{
    if (throttle > DEADBAND_HI && !endstop) {
        return (float)stick_to_duty(throttle - DEADBAND_HI, 1000) * FWD_LIMIT_PCT / 1000.0f;
    }
    if (throttle < DEADBAND_LO) {
        return -(float)stick_to_duty(DEADBAND_LO - throttle, 1000) * REV_LIMIT_PCT / 1000.0f;
    }
    return 0.0f; /* neutral, or forward blocked by endstop */
}

void app_main(void)
{
    motor_start();
    endstop_start();
    servo_start();
    crsf_start();
    encoder_start();
    ESP_ERROR_CHECK(swing_link_start());
    xTaskCreate(report_task, "report", 4096, NULL, 2, NULL);

    static vel_est_t est;
    static vel_ctrl_t vel;
    const vel_ctrl_config_t vcfg = {
        .kff = VEL_KFF,
        .kp = VEL_KP,
        .ki = VEL_KI,
        .i_max_pct = 100.0f,
        .accel_in_s2 = VEL_ACCEL_IN_S2,
        .stall_in_s = 1.0f,
        .stall_ms = 500,
    };
    vel_est_init(&est, VEL_FILTER_S);
    vel_ctrl_init(&vel, &vcfg);

    static damp_t damp;
    const damp_cfg_t dcfg = {
        .max_in_s = WINCH_MAX_IN_S,
        .kp = HOLD_KP,
        .hold_max_in_s = HOLD_MAX_IN_S,
        .tol_in = HOLD_TOL_IN,
        .resume_in = HOLD_RESUME_IN,
        .leash_in = HOLD_LEASH_IN,
        .min_in = VEL_LEN_MIN_IN,
        .max_in = VEL_LEN_MAX_IN,
        .accel_in_s2 = DAMP_ACCEL_IN_S2,
        .stroke_want_in = DAMP_STROKE_IN,
        .cycle_min_in = DAMP_MIN_LEN_IN,
        .rig_in = RIGGING_IN,
    };
    damp_init(&damp, &dcfg);

    static mode_select_t sel;
    const mode_select_cfg_t scfg = {
        .settle_s = SELECT_SETTLE_S,
        .bump_delay_s = BUMP_DELAY_S,
        .bump_ticks = BUMP_MS / CTRL_PERIOD_MS,
    };
    mode_select_init(&sel, &scfg);

    crsf_channels_t ch = {0};
    int64_t last_frame_us = 0;
    bool link_ok = false;
    bool flick_prev = true;     /* the switch must be seen low before the first flick counts */
    bool zeroed = false;        /* zeroed, and the count still valid */
    bool hold_running = false;  /* hold mode ran the motor on the previous pass */
    float longest_in = 0.0f;    /* longest line during a damping cycle, for the log */
    bool wait_center = true;    /* the stick does nothing until it has been centered */
    winch_mode_t mode_prev = MODE_LOCKED;

    vTaskPrioritySet(NULL, CTRL_TASK_PRIO);
    TickType_t wake = xTaskGetTickCount();
    int64_t last_us = esp_timer_get_time();

    for (;;) {
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
        const int64_t now = esp_timer_get_time();
        float dt = (float)(now - last_us) * 1e-6f;
        last_us = now;
        if (dt > 0.05f) {
            dt = 0.05f;
        }

        /* ---- radio ---- */
        const bool new_frame = xQueueReceive(ChannelQueue, &ch, 0) == pdTRUE;
        if (new_frame) {
            last_frame_us = now;
            link_ok = true;
        } else if (now - last_frame_us > (int64_t)FAILSAFE_MS * 1000) {
            link_ok = false;
        }
        s_link_ok = link_ok;
        bool flick = false;

        if (new_frame) {
            const bool flick_now = crsf_to_us(CH_DAMP(ch)) > DAMP_THRESHOLD;
            flick = flick_now && !flick_prev;
            flick_prev = flick_now;
        }

        /* ---- line length and speed ---- */
        double len_in = 0.0;
        bool len_ok = false;
        if (s_enc_ok) {
            as5600_state_t st;
            as5600_get_state(&s_enc, &st);
            len_in = (double)st.count * INCHES_PER_COUNT;
            len_ok = st.valid;
            if (len_ok) {
                vel_est_update(&est, len_in, st.sample_time_us);
            } else {
                vel_est_reset(&est);
            }
        }
        s_vel_in_s = est.vel_in_s;

        if (zeroed && !len_ok) {
            zeroed = false;
            ESP_LOGW(TAG, "line count invalid: locking. Zero again (button 6) to use HOLD");
        }

        /* ---- signal lost: brake; the lock servo holds its last pulse ---- */
        if (!link_ok) {
            motor_brake();
            s_armed = false;
            s_damping = false;
            mode_select_link_lost(&sel);
            damp.cycling = false;
            hold_running = false;
            flick_prev = true; /* no flick on reconnect if the switch was left high */
            wait_center = true;
            continue;
        }

        const int throttle = crsf_to_us(CH_THROTTLE(ch));
        const bool armed = crsf_to_us(CH_ARM(ch)) >= ARM_THRESHOLD;
        const bool endstop = endstop_pressed();
        s_armed = armed;

        /* ---- selector: mode, ratchet, zero, bump ---- */
        s_select_us = crsf_to_us(CH_SELECT(ch));
        mode_select_step(&sel, s_select_us, armed, zeroed, dt);
        if (sel.zero) {
            if (s_enc_ok) {
                as5600_set_count(&s_enc, 0);
                vel_est_rebase(&est); /* the jump to 0 isn't line speed */
                zeroed = true;
                ESP_LOGI(TAG, "line counter zeroed (was %.2f in)", len_in);
            } else {
                ESP_LOGW(TAG, "zero requested but encoder offline");
            }
        }
        if (sel.mode != mode_prev) {
            ESP_LOGI(TAG, "mode %s", mode_name(sel.mode));
            wait_center = true;
        }
        mode_prev = sel.mode;
        s_mode = sel.mode;
        s_lock_us = sel.ratchet_open ? RATCHET_OPEN_US : RATCHET_LOCKED_US;
        if (new_frame) {
            servo_write_us(&s_servos, LOCK_SERVO_CH, (uint32_t)s_lock_us);
        }

        /* ---- stick: must be centered once before it drives ---- */
        if (!sel.drive) {
            wait_center = true;
        } else if (throttle >= DEADBAND_LO && throttle <= DEADBAND_HI) {
            wait_center = false;
        }
        const int stick = wait_center ? STICK_CENTER_US : throttle;

        /* ---- hold: whenever it starts running, hold right here ---- */
        const bool hold_now = sel.mode == MODE_HOLD && sel.drive;
        const float len = (float)len_in;
        if (damp.cycling && !hold_now) {
            damp.cycling = false;
            ESP_LOGW(TAG, "DAMP cancelled");
        }
        if (hold_now && !hold_running) {
            damp_capture(&damp, len);
            vel_ctrl_reset(&vel); /* also clears a fault */
            ESP_LOGI(TAG, "HOLD at %.1f in", len_in);
        }
        hold_running = hold_now;

        /* ---- control: out_pct is + = forward (retract) ---- */
        float out_pct = 0.0f;
        if (hold_now) {
            if (flick) {
                const bool repeat = damp.cycling;
                if (!endstop && !vel.fault && damp_flick(&damp, len, DAMP_G_IN_S2)) {
                    longest_in = repeat ? longest_in : len;
                    ESP_LOGI(TAG, "DAMP: line %.1f in, T %.2f s, stroke %.1f in, %.2f s per move%s", len_in,
                             (double)damp.period_s, (double)damp.stroke_in, (double)damp.move_s,
                             damp.stroke_cut ? " (stroke cut: speed or acceleration limit)" : "");
                } else {
                    ESP_LOGW(TAG, "DAMP ignored: endstop, fault, line too short or at its limit, or still paying out");
                }
            }
            if (damp.cycling && (endstop || vel.fault)) {
                damp_capture(&damp, len);
                ESP_LOGW(TAG, "DAMP cancelled: endstop or fault. Holding %.1f in", len_in);
            }
            const bool was_cycling = damp.cycling;
            float cmd = damp_step(&damp, len, stick_to_speed(stick), !endstop, true, dt);
            if (was_cycling) {
                longest_in = len > longest_in ? len : longest_in;
                if (!damp.cycling) {
                    ESP_LOGI(TAG, "DAMP done: paid out %.1f of %.1f in, middle of pay-out %.2f s, of reel-in %.2f s, "
                             "now %+.1f in from target",
                             (double)(longest_in - damp.target_in), (double)damp.stroke_in,
                             (double)(damp.payout_at_s + 0.5f * damp.move_s),
                             (double)(damp.reel_at_s + 0.5f * damp.move_s),
                             len_in - (double)damp.target_in);
                }
            }
            /* The profile is its own ramp: let the velocity loop follow it. */
            vel.cfg.accel_in_s2 = damp.cycling ? 2.0f * DAMP_ACCEL_IN_S2 : VEL_ACCEL_IN_S2;
            cmd = vel_limit_to_range(cmd, len_in, VEL_LEN_MIN_IN, VEL_LEN_MAX_IN,
                                     damp.cycling ? DAMP_ACCEL_IN_S2 : VEL_DECEL_IN_S2);
            const bool was_fault = vel.fault;
            vel_ctrl_step(&vel, cmd, est.vel_in_s, !endstop, true, dt);
            if (vel.fault && !was_fault) {
                ESP_LOGE(TAG, "HOLD FAULT: full power but the line isn't moving that way. "
                              "Disarm or press another button to clear.");
            }
            out_pct = -vel.out_pct; /* controller: + = pay out */
        } else if (sel.mode == MODE_MANUAL && sel.drive) {
            out_pct = manual_output(stick, endstop);
        }
        s_hold_target_in = damp.target_in;
        s_damping = damp.cycling;
        s_vel_sp_in_s = vel.setpoint_in_s;
        s_vel_i_pct = vel.i_pct;
        s_vel_fault = vel.fault;

        /* ---- output: bump overrides the mode, arm overrides everything ---- */
        if (sel.bump) {
            out_pct = 100.0f; /* ignores endstop */
        }
        if (!armed) {
            out_pct = 0.0f;
        }
        motor_apply(out_pct);
    }
}
