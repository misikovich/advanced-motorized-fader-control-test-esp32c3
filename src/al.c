// esp-idf headers come first, before al.h defines min/max as macros
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"

#include "al.h"

static const char* TAG = "al";

#define AL_PIN_COUNT 32
#define AL_PIN_NONE  0xFF

#define AL_PWM_FREQ_HZ 20000  // above audible, so the motor does not whine
#define AL_PWM_MODE    LEDC_LOW_SPEED_MODE
#define AL_PWM_TIMER   LEDC_TIMER_0
#define AL_PWM_RES     LEDC_TIMER_8_BIT
#define AL_PWM_FULL    256  // the duty register is 0..256, so 256 is a true 100%

static u8 pwm_chan[AL_PIN_COUNT];  // pin -> ledc channel, AL_PIN_NONE when unassigned
static u8 pwm_next;                // next free ledc channel

static void al_pwm_setup(void) {
    static bool ready;
    if (ready) return;
    ready = true;

    for (u8 i = 0; i < AL_PIN_COUNT; i++) pwm_chan[i] = AL_PIN_NONE;

    ledc_timer_config_t timer = {
        .speed_mode      = AL_PWM_MODE,
        .timer_num       = AL_PWM_TIMER,
        .duty_resolution = AL_PWM_RES,
        .freq_hz         = AL_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
}

void al_pwm_init(u8 pin) {
    al_pwm_setup();

    if (pin >= AL_PIN_COUNT || pwm_chan[pin] != AL_PIN_NONE) return;
    if (pwm_next >= SOC_LEDC_CHANNEL_NUM)
    {
        ESP_LOGE(TAG, "out of ledc channels, gpio %u left unconfigured", pin);
        return;
    }

    ledc_channel_config_t chan = {
        .gpio_num   = pin,
        .speed_mode = AL_PWM_MODE,
        .channel    = pwm_next,
        .timer_sel  = AL_PWM_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&chan));
    pwm_chan[pin] = pwm_next++;
}

void al_pwm_write(u8 pin, u8 duty) {
    if (pin >= AL_PIN_COUNT || pwm_chan[pin] == AL_PIN_NONE) return;

    u32 raw = (duty == AL_PWM_MAX) ? AL_PWM_FULL : duty;
    ledc_set_duty(AL_PWM_MODE, pwm_chan[pin], raw);
    ledc_update_duty(AL_PWM_MODE, pwm_chan[pin]);
}

// ------------------------------------------------------------------- adc

static adc_oneshot_unit_handle_t adc_handle[SOC_ADC_PERIPH_NUM];
static u8  adc_chan[AL_PIN_COUNT];  // pin -> adc channel, AL_PIN_NONE when unassigned
static u8  adc_unit[AL_PIN_COUNT];  // pin -> adc unit
static u16 adc_last[AL_PIN_COUNT];  // last good reading, held over a failed conversion

static void al_adc_setup(void) {
    static bool ready;
    if (ready) return;
    ready = true;

    for (u8 i = 0; i < AL_PIN_COUNT; i++) adc_chan[i] = AL_PIN_NONE;
}

void al_adc_init(u8 pin) {
    al_adc_setup();

    if (pin >= AL_PIN_COUNT) return;

    // the gpio number is all we have, so let the driver tell us where it lands
    adc_unit_t unit;
    adc_channel_t chan;
    if (adc_oneshot_io_to_channel(pin, &unit, &chan) != ESP_OK)
    {
        ESP_LOGE(TAG, "gpio %u is not an adc pin", pin);
        return;
    }

    if (adc_handle[unit] == NULL)
    {
        adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = unit };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle[unit]));
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,  // full 0..3.3v swing
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle[unit], chan, &chan_cfg));

    adc_chan[pin] = chan;
    adc_unit[pin] = unit;
}

u16 al_adc_read(u8 pin) {
    if (pin >= AL_PIN_COUNT || adc_chan[pin] == AL_PIN_NONE) return 0;

    // holding the last good reading matters in a position loop: reporting 0 on a failed
    // conversion reads as "fader is at the bottom" and commands full scale drive
    int raw = 0;
    if (adc_oneshot_read(adc_handle[adc_unit[pin]], adc_chan[pin], &raw) != ESP_OK)
        return adc_last[pin];

    adc_last[pin] = (u16)clamp(raw, 0, AL_ADC_MAX);
    return adc_last[pin];
}

// ------------------------------------------------------------------ clock

u32 al_millis(void) {
    return (u32)(esp_timer_get_time() / 1000);
}
