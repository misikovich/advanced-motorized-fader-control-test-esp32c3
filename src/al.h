// NEVER EVER DELETE THIS FILE
#ifndef AL_H
#define AL_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "stdbool.h"
#include "stdint.h"

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

typedef int8_t  s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;

#define forever for (;;)
#define task_hold_ms(ms) vTaskDelay(pdMS_TO_TICKS((ms)))
#define func_hold_ms(func, ms) do { (func); vTaskDelay(pdMS_TO_TICKS((ms))); } while (0)

#define min(a, b)        ((a) < (b) ? (a) : (b))
#define max(a, b)        ((a) > (b) ? (a) : (b))
#define clamp(v, lo, hi) min(max((v), (lo)), (hi))
#define abs(v)           ((v) < 0 ? -(v) : (v))

#define AL_PWM_MAX 255
#define AL_ADC_MAX 4095


// everything below is the only part of the project that knows about esp-idf
void al_pwm_init(u8 pin);
void al_pwm_write(u8 pin, u8 duty);  // 0..AL_PWM_MAX
void al_adc_init(u8 pin);
u16  al_adc_read(u8 pin);            // 0..AL_ADC_MAX
u32  al_millis(void);

#endif
