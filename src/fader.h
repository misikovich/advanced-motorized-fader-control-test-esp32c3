#ifndef FADER_H
#define FADER_H

#include "al.h"

// --- control loop ---------------------------------------------------------
// LOCK_RANGE and DRIVE_MIN are coupled: the fader approaches at DRIVE_MIN and then brakes,
// so the lock band has to be wide enough to absorb that much overshoot. Tightening
// LOCK_RANGE only helps once DRIVE_MIN comes down.
#define FADER_LOCK_RANGE      20    // adc counts; inside this the fader is settled
#define FADER_KP              12   // proportional gain, applied as (err * KP) / 32
#define FADER_DRIVE_MAX       127
#define FADER_DRIVE_MIN       50   // stiction floor; slow decay needs far less than fast did
#define FADER_TICK_MS         5    // 200 hz control loop
#define FADER_MOVE_TIMEOUT_MS 1500
#define FADER_OVERSAMPLE      8
#define FADER_RISE_MS         100

// --- calibration ----------------------------------------------------------
#define FADER_CAL_DRIVE       100
#define FADER_CAL_STEP_MS     20
#define FADER_CAL_STILL       6    // travel per step below this counts as "not moving"
#define FADER_CAL_STILL_STEPS 15    // consecutive still steps that mean we hit the end stop
#define FADER_CAL_MAX_STEPS   150  // ~3 s of travel before we give up
#define FADER_CAL_MIN_SPAN    512  // a smaller span means the motor or pot is disconnected

typedef struct
{
    volatile u16 head_pos;
    u16 head_min;
    u16 head_max;
    u16 span;
    s8 drive;  // last command handed to the motor
    u8 adc_pin;
    u8 drv1_pin;
    u8 drv2_pin;
    u8 id;
    bool inverted;
    bool calibrated;
} Fader;

void fader_init(Fader* f);
u16  fader_pos_get_raw(Fader* f);
u16  fader_pos_get_filtered(Fader* f);  // rolling filter
void fader_calibrate(Fader* f);         // min-max calibration
void fader_actuate(Fader* f, s8 v, bool brake);
float fader_rise(u32 elapsed_ms);  // 0..1 soft start ramp over FADER_RISE_MS
bool fader_step_to(Fader* f, u16 target, float rise);  // one control iteration; true once settled
void fader_moveto_target(Fader* f, u16 target);
u16 fader_from_percent(Fader* f, float p);  // calibrated adc position from 0..100 percent

#endif
