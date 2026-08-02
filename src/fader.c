#include "fader.h"

void fader_init(Fader* f) {
    al_adc_init(f->adc_pin);
    al_pwm_init(f->drv1_pin);
    al_pwm_init(f->drv2_pin);

    fader_actuate(f, 0, false);  // coast until someone asks for movement

    // safe defaults so the fader is usable, if uncalibrated, before fader_calibrate runs
    f->head_min   = 0;
    f->head_max   = AL_ADC_MAX;
    f->span       = AL_ADC_MAX;
    f->calibrated = false;

    fader_pos_get_filtered(f);
}

u16 fader_pos_get_raw(Fader* f) {
    return al_adc_read(f->adc_pin);
}

u16 fader_pos_get_filtered(Fader* f) {
    // oversample and average: no lag, no dead zone, no state to keep between calls
    u32 sum = 0;
    for (u8 i = 0; i < FADER_OVERSAMPLE; i++) sum += fader_pos_get_raw(f);

    f->head_pos = sum / FADER_OVERSAMPLE;
    return f->head_pos;
}

void fader_actuate(Fader* f, s8 v, bool brake) {
    // -127..127
    // sign defines direction
    // number defines power
    if (brake)
    {
        // both sides high shorts the motor windings, which is what stops it dead
        al_pwm_write(f->drv1_pin, AL_PWM_MAX);
        al_pwm_write(f->drv2_pin, AL_PWM_MAX);
        f->drive = 0;
        return;
    }

    v = clamp(v, -FADER_DRIVE_MAX, FADER_DRIVE_MAX);
    f->drive = v;

    s16 dir = f->inverted ? -(s16)v : (s16)v;
    if (dir == 0)
    {
        al_pwm_write(f->drv1_pin, 0);  // both low is coast
        al_pwm_write(f->drv2_pin, 0);
        return;
    }

    // slow decay: hold one input high and pwm the other inverted, so the off phase shorts
    // the winding instead of letting it float. Far more torque per unit of duty than fast
    // decay, which is what keeps the working duty low. Costs more ripple current, and more
    // heating whenever the motor is loaded.
    u8 duty = (u8)((abs(dir) * AL_PWM_MAX) / FADER_DRIVE_MAX);
    u8 off  = AL_PWM_MAX - duty;

    if (dir > 0)
    {
        al_pwm_write(f->drv1_pin, AL_PWM_MAX);
        al_pwm_write(f->drv2_pin, off);
    } else
    {
        al_pwm_write(f->drv2_pin, AL_PWM_MAX);
        al_pwm_write(f->drv1_pin, off);
    }
}

// soft start: 0 at the beginning of a move, 1 once FADER_RISE_MS has elapsed. Kept as a
// function so the ramp cannot be written backwards, or lost to integer division, at each
// call site
float fader_rise(u32 elapsed_ms) {
    if (elapsed_ms >= FADER_RISE_MS) return 1.0f;
    return (float)elapsed_ms / (float)FADER_RISE_MS;
}

bool fader_step_to(Fader* f, u16 target, float rise) {
    s32 err = (s32)target - (s32)fader_pos_get_filtered(f);

    if (abs(err) <= FADER_LOCK_RANGE)
    {
        // if fader pos is within defined range assume it reached the target
        fader_actuate(f, 0, true);
        return true;
    }

    // /32 maps a full scale error onto full drive at KP 8, so KP reads as a plain multiplier
    s32 v = (err * FADER_KP) / 32;
    v = clamp(v, -FADER_DRIVE_MAX, FADER_DRIVE_MAX);

    // direction comes from err, not v: v rounds to zero on small errors, and a zero v
    // would otherwise always kick the motor the positive way
    if (abs(v) < FADER_DRIVE_MIN) v = (err < 0) ? -FADER_DRIVE_MIN : FADER_DRIVE_MIN;

    // the ramp is a ceiling on the whole command and starts at zero, so a move eases up to
    // FADER_DRIVE_MIN instead of stepping straight onto it. That step was the start click.
    // The motor does not move through the first part of the ramp, which is the point.
    s32 ceiling = (s32)(FADER_DRIVE_MAX * rise);
    v = clamp(v, -ceiling, ceiling);

    fader_actuate(f, (s8)v, false);
    return false;
}

void fader_moveto_target(Fader* f, u16 target) {
    if (f->calibrated) target = clamp(target, f->head_min, f->head_max);

    u32 start   = al_millis();
    u32 elapsed = 0;
    while (!fader_step_to(f, target, fader_rise(elapsed)))
    {
        // unsigned subtraction, so this still holds across the 49 day millis rollover
        elapsed = al_millis() - start;
        if (elapsed > FADER_MOVE_TIMEOUT_MS)
        {
            // jammed, or a hand is holding the knob: stop rather than cook the motor
            fader_actuate(f, 0, true);
            return;
        }
        task_hold_ms(FADER_TICK_MS);
    }
}

// drive one way until the position stops changing, which means we hit an end stop
static u16 fader_seek_end(Fader* f, s8 drive) {
    u16 last = fader_pos_get_filtered(f);
    u8 still = 0;

    for (u16 i = 0; i < FADER_CAL_MAX_STEPS; i++)
    {
        fader_actuate(f, drive, false);
        task_hold_ms(FADER_CAL_STEP_MS);

        // a few consecutive still steps, so stiction on the first step is not mistaken
        // for the end of travel
        u16 now = fader_pos_get_filtered(f);
        still = (abs((s32)now - (s32)last) < FADER_CAL_STILL) ? still + 1 : 0;
        last = now;

        if (still >= FADER_CAL_STILL_STEPS) break;
    }

    fader_actuate(f, 0, true);
    return last;
}

void fader_calibrate(Fader* f) {
    u16 low  = fader_seek_end(f, -FADER_CAL_DRIVE);
    u16 high = fader_seek_end(f, +FADER_CAL_DRIVE);

    f->head_min   = low;
    f->head_max   = high;
    f->span       = high - low;
    f->calibrated = f->span >= FADER_CAL_MIN_SPAN;
}

// 0 is head_min, 100 is head_max, so the caller can talk in fader travel instead of raw
// adc counts. Falls back on the full scale defaults fader_init sets when uncalibrated.
u16 fader_from_percent(Fader* f, float p) {
    p = clamp(p, 0.0f, 100.0f);
    return f->head_min + (u16)(((float)f->span * p) / 100.0f + 0.5f);
}