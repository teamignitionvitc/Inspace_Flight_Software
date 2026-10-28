#include "buzzer.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include "hal/hal_timer.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include <stdio.h>

#if ENABLE_BUZZER

static uint slice_num = 0;
static uint pwm_chan = 0;
static uint32_t current_freq_hz = 0;
static bool buzzer_inited = false;

void buzzer_init(void) {
    gpio_init(PIN_BUZZER);
    gpio_set_dir(PIN_BUZZER, GPIO_OUT);
    gpio_put(PIN_BUZZER, 0);

    slice_num = pwm_gpio_to_slice_num(PIN_BUZZER);
    pwm_chan = pwm_gpio_to_channel(PIN_BUZZER);

    pwm_config config = pwm_get_default_config();
    // 125.0f divider on 125 MHz sys_clk gives 1.0 MHz counter (1 tick = 1 microsecond)
    pwm_config_set_clkdiv(&config, 125.0f);
    pwm_config_set_wrap(&config, 1000);
    pwm_init(slice_num, &config, false);
    pwm_set_chan_level(slice_num, pwm_chan, 0);

    current_freq_hz = 0;
    buzzer_inited = true;

    #if ENABLE_USB_DEBUG
    printf("[Buzzer] Initialized on GP%d (PWM Slice %d, Chan %d)\n",
           PIN_BUZZER, slice_num, pwm_chan);
    #endif
}

void buzzer_tone(uint32_t freq_hz) {
    if (!buzzer_inited) {
        buzzer_init();
    }

    // Skip hardware reconfiguration if frequency hasn't changed
    if (freq_hz == current_freq_hz) {
        return;
    }
    current_freq_hz = freq_hz;

    if (freq_hz == 0) {
        // Silence: disable PWM and set pin LOW firmly
        pwm_set_chan_level(slice_num, pwm_chan, 0);
        pwm_set_enabled(slice_num, false);
        gpio_set_function(PIN_BUZZER, GPIO_FUNC_SIO);
        gpio_set_dir(PIN_BUZZER, GPIO_OUT);
        gpio_put(PIN_BUZZER, 0);
    } else {
        // Output 50% square wave at requested frequency
        gpio_set_function(PIN_BUZZER, GPIO_FUNC_PWM);
        uint32_t wrap = 1000000 / freq_hz;
        if (wrap > 65535) wrap = 65535;
        if (wrap < 4) wrap = 4;

        pwm_set_wrap(slice_num, (uint16_t)wrap);
        pwm_set_chan_level(slice_num, pwm_chan, (uint16_t)(wrap / 2));
        pwm_set_enabled(slice_num, true);
    }
}

void buzzer_off(void) {
    buzzer_tone(0);
}

void buzzer_test(void) {
    // Quick test sequence: 3-tone chirp
    buzzer_tone(1760);
    hal_timer_delay_ms(100);
    buzzer_tone(2349);
    hal_timer_delay_ms(100);
    buzzer_tone(3136);
    hal_timer_delay_ms(150);
    buzzer_off();
}

void buzzer_update(flight_state_t state, bool is_armed, uint32_t now_ms) {
    static flight_state_t last_state = (flight_state_t)999;
    static bool last_armed = false;
    static uint32_t state_start_ms = 0;

    // Reset pattern phase on flight state or armed status transition
    if (state != last_state || is_armed != last_armed) {
        last_state = state;
        last_armed = is_armed;
        state_start_ms = now_ms;
    }

    uint32_t elapsed = now_ms - state_start_ms;

    // 1. ARMED: 3 different frequencies beep (Ascending tri-tone warning pattern)
    // Plays Tone 1 -> Tone 2 -> Tone 3, repeating every 1.0 second
    if (is_armed && (state == STATE_PAD_IDLE || state == STATE_SAFE)) {
        uint32_t phase = elapsed % 1000;
        if (phase < 80) {
            buzzer_tone(1760); // Frequency 1: Note A6 (1760 Hz)
        } else if (phase < 120) {
            buzzer_tone(0);    // Gap
        } else if (phase < 200) {
            buzzer_tone(2349); // Frequency 2: Note D7 (2349 Hz)
        } else if (phase < 240) {
            buzzer_tone(0);    // Gap
        } else if (phase < 320) {
            buzzer_tone(3136); // Frequency 3: Note G7 (3136 Hz)
        } else {
            buzzer_tone(0);    // Silence until next 1-second mark
        }
        return;
    }

    // 2. SAFE MODE: Slow beeps
    // A clean 100ms chirp at 1800 Hz repeating every 2.0 seconds
    if (state == STATE_SAFE) {
        uint32_t phase = elapsed % 2000;
        if (phase < 100) {
            buzzer_tone(1800); // 1800 Hz slow beep
        } else {
            buzzer_tone(0);
        }
        return;
    }

    // 3. LANDED: Continuous loud buzz locator beacon
    // Piercing continuous 2500 Hz tone to allow recovery search in fields
    if (state == STATE_LANDED) {
        buzzer_tone(2500); // Continuous buzz
        return;
    }

    // 4. PAD IDLE (Disarmed): Gentle double chirp every 2.5 seconds
    if (state == STATE_PAD_IDLE) {
        uint32_t phase = elapsed % 2500;
        if (phase < 50) {
            buzzer_tone(1800);
        } else if (phase < 120) {
            buzzer_tone(0);
        } else if (phase < 170) {
            buzzer_tone(1800);
        } else {
            buzzer_tone(0);
        }
        return;
    }

    // 5. IN-FLIGHT: Silent
    // During ascent, coast, apogee, and descent, keep buzzer OFF
    // to prevent acoustic pressure oscillations on the barometer & save battery
    if (state == STATE_POWERED_ASCENT || 
        state == STATE_COAST || 
        state == STATE_APOGEE_DETECTED || 
        state == STATE_PAYLOAD_SEPARATION || 
        state == STATE_DESCENT) {
        buzzer_tone(0);
        return;
    }

    // Default / Boot / Other state: silence
    buzzer_tone(0);
}

#else

// Stubs when buzzer disabled
void buzzer_init(void) {}
void buzzer_tone(uint32_t freq_hz) { (void)freq_hz; }
void buzzer_off(void) {}
void buzzer_test(void) {}
void buzzer_update(flight_state_t state, bool is_armed, uint32_t now_ms) {
    (void)state; (void)is_armed; (void)now_ms;
}

#endif // ENABLE_BUZZER
