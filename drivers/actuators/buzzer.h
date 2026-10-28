#ifndef BUZZER_H
#define BUZZER_H

#include <stdbool.h>
#include <stdint.h>
#include "flight/state_machine.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize buzzer GPIO pin and RP2040 hardware PWM peripheral.
 */
void buzzer_init(void);

/**
 * @brief Directly output a tone frequency.
 * @param freq_hz Frequency in Hz (e.g. 1000 to 5000 Hz). 0 = silence (turned off).
 */
void buzzer_tone(uint32_t freq_hz);

/**
 * @brief Non-blocking state update function. Must be called periodically (e.g. 100 Hz).
 * 
 * Audible acoustic state patterns:
 * - STATE_SAFE: Slow beeps (100ms chirp every 2.0s at 1800 Hz)
 * - Armed (STATE_PAD_IDLE): 3 ascending frequency beeps (1760 Hz -> 2349 Hz -> 3136 Hz) every 1.0s
 * - Disarmed (STATE_PAD_IDLE): Reassuring double chirp every 2.5s
 * - STATE_LANDED: Continuous loud buzzing (2500 Hz locator beacon)
 * - In-flight (ASCENT, COAST, APOGEE, DESCENT): Silent to prevent acoustic sensor disturbance
 * - STATE_ABORT: Rapid 2-tone alarm siren
 * 
 * @param state Current flight state
 * @param is_armed System armed status
 * @param now_ms Current system timestamp in milliseconds
 */
void buzzer_update(flight_state_t state, bool is_armed, uint32_t now_ms);

/**
 * @brief Silence buzzer immediately.
 */
void buzzer_off(void);

/**
 * @brief Run a short audible power-on check or test tone.
 */
void buzzer_test(void);

#ifdef __cplusplus
}
#endif

#endif // BUZZER_H
