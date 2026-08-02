#include "fader.h"
#include "stdio.h"

#define F1_POS_ADC_PIN 1
#define F1_DRV_IN1_PIN 5
#define F1_DRV_IN2_PIN 6

#define SWEEP_PAUSE_MS 500
#define REPORT_EVERY   4  // telemetry at ~50 hz out of the 200 hz control loop

// Bench mode: skip the fader logic entirely and walk the driver inputs through every
// h-bridge state, so they can be scoped without calibration parking the pins. Set to 0
// for normal fader operation.
#define PIN_TOGGLE_TEST 0
#define TOGGLE_PHASE_MS 500

Fader F1 = {
    .adc_pin  = F1_POS_ADC_PIN,
    .drv1_pin = F1_DRV_IN1_PIN,
    .drv2_pin = F1_DRV_IN2_PIN,
    .inverted = true,
    .id       = 1
};

// teleplot format: graphs live in vs code, still readable in a plain serial monitor
static void report(u16 target) {
    printf(">pos:%u\n>target:%u\n>drive:%d\n",
           (unsigned)F1.head_pos, (unsigned)target, F1.drive);
}

// same control law as fader_moveto_target, but stepped by hand so every iteration
// can be reported
static void sweep_to(u16 target) {
    u32 start   = al_millis();
    u32 elapsed = 0;
    u8 tick = 0;

    while (!fader_step_to(&F1, target, fader_rise(elapsed)))
    {
        elapsed = al_millis() - start;
        if (elapsed > FADER_MOVE_TIMEOUT_MS)
        {
            fader_actuate(&F1, 0, true);
            printf(">>>>>>>>>>>>>>>>>stall:1<<<<<<<<<<<<<<<<<<\n");
            break;
        }

        if (++tick % REPORT_EVERY == 0) report(target);
        task_hold_ms(FADER_TICK_MS);
    }

    report(target);
}

#if PIN_TOGGLE_TEST

typedef struct
{
    const char* name;
    u8 in1;
    u8 in2;
} DriveTest;

static const DriveTest DRIVE_TEST[] = {
    { "forward", AL_PWM_MAX,     0          },
    { "coast",   0,              0          },
    { "reverse", 0,              AL_PWM_MAX },
    { "brake",   AL_PWM_MAX,     AL_PWM_MAX },
    // identical to forward while AL_PWM_DIGITAL is on, but becomes a real 50% duty square
    // once ledc is back, so this doubles as the pwm test later
    { "half fwd", AL_PWM_MAX / 2, 0         },
};

static void pin_toggle_test(void) {
    printf("pin toggle test: in1=gpio%u in2=gpio%u adc=gpio%u, %u ms per state\n",
           F1_DRV_IN1_PIN, F1_DRV_IN2_PIN, F1_POS_ADC_PIN, TOGGLE_PHASE_MS);

    forever {
        for (u8 i = 0; i < sizeof(DRIVE_TEST) / sizeof(DRIVE_TEST[0]); i++)
        {
            const DriveTest* s = &DRIVE_TEST[i];
            al_pwm_write(F1.drv1_pin, s->in1);
            al_pwm_write(F1.drv2_pin, s->in2);

            // raw position too, so this also shows whether the pot moves when it should
            printf("%-8s in1=%3u in2=%3u pos=%u\n",
                   s->name, s->in1, s->in2, (unsigned)fader_pos_get_raw(&F1));
            task_hold_ms(TOGGLE_PHASE_MS);
        }
    }
}

#endif

void app_main(void) {
    fader_init(&F1);

    task_hold_ms(2000);

    printf("calibrating...\n");
    fader_calibrate(&F1);
    printf("fader=%u min=%u max=%u span=%u inverted=%d calibrated=%d\n",
           (unsigned)F1.id, (unsigned)F1.head_min, (unsigned)F1.head_max, (unsigned)F1.span,
           F1.inverted, F1.calibrated);

    forever {
        func_hold_ms(sweep_to(F1.head_min), SWEEP_PAUSE_MS);
        func_hold_ms(sweep_to(fader_from_percent(&F1, 20.0f)), SWEEP_PAUSE_MS);
        func_hold_ms(sweep_to(fader_from_percent(&F1, 40.0f)), SWEEP_PAUSE_MS);
        func_hold_ms(sweep_to(fader_from_percent(&F1, 50.0f)), SWEEP_PAUSE_MS);
        func_hold_ms(sweep_to(fader_from_percent(&F1, 60.0f)), SWEEP_PAUSE_MS);
        func_hold_ms(sweep_to(fader_from_percent(&F1, 80.0f)), SWEEP_PAUSE_MS);
        func_hold_ms(sweep_to(F1.head_max), SWEEP_PAUSE_MS);
    }
}
