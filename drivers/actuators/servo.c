#include "servo.h"
#include "hal/hal_pwm.h"
#include "hal/hal_timer.h"
#include "config/config.h"

#include "hardware/gpio.h"

static bool pwm_inited = false;

void servo_init(void) {
    // Keep GP15 (E32/E220 M0) LOW at boot to set to Normal Mode (0,0)
    gpio_init(PIN_PARACHUTE_SERVO);
    gpio_set_dir(PIN_PARACHUTE_SERVO, GPIO_OUT);
    gpio_put(PIN_PARACHUTE_SERVO, 0); // Set LOW for Normal Mode
    pwm_inited = false;
}

void servo_set_parachute_angle(float angle_deg) {
    if (!pwm_inited) {
        hal_pwm_init_servo(PIN_PARACHUTE_SERVO);
        pwm_inited = true;
    }
    hal_pwm_set_servo_angle(PIN_PARACHUTE_SERVO, angle_deg);
}

void servo_test(void) {
    // Sweep the servo for testing
    servo_set_parachute_angle(SERVO_DEPLOYED_ANGLE);
    hal_timer_delay_ms(1000);
    servo_set_parachute_angle(SERVO_ARMED_ANGLE);
}
