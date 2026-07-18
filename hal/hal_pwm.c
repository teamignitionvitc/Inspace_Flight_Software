#include "hal_pwm.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"

void hal_pwm_init_servo(unsigned int pin) {
    // 1. Tell GPIO to use PWM function
    gpio_set_function(pin, GPIO_FUNC_PWM);
    
    // 2. Find PWM slice and channel
    uint slice_num = pwm_gpio_to_slice_num(pin);
    
    // 3. Configure clock divider (125.0f for 125 MHz clock gives 1 us per tick)
    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv(&config, 125.0f);
    
    // 4. Set wrap to 20,000 (20 ms period at 1 us/tick = 50 Hz frequency)
    pwm_config_set_wrap(&config, 20000);
    
    // 5. Apply configuration and enable PWM slice
    pwm_init(slice_num, &config, true);
}

void hal_pwm_set_servo_angle(unsigned int pin, float angle_deg) {
    // Clamp angle between 0 and 180 degrees
    if (angle_deg < 0.0f) angle_deg = 0.0f;
    if (angle_deg > 180.0f) angle_deg = 180.0f;
    
    // Map angle (0 to 180 deg) to pulse width (1000 us to 2000 us)
    // 1000 us is typical 0 degrees, 2000 us is typical 180 degrees
    uint32_t pulse_width_us = 1000 + (uint32_t)((angle_deg / 180.0f) * 1000.0f);
    
    // Set PWM compare value (duty cycle)
    pwm_set_gpio_level(pin, pulse_width_us);
}
