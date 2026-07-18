#include "servo.h"
#include "hal/hal_pwm.h"
#include "hal/hal_timer.h"
#include "config/config.h"

void servo_init(void) {
    hal_pwm_init_servo(PIN_PARACHUTE_SERVO);
    // Initialize to default locked/armed angle
    hal_pwm_set_servo_angle(PIN_PARACHUTE_SERVO, SERVO_ARMED_ANGLE);
}

void servo_set_parachute_angle(float angle_deg) {
    hal_pwm_set_servo_angle(PIN_PARACHUTE_SERVO, angle_deg);
}

void servo_test(void) {
    // Sweep the servo for testing
    servo_set_parachute_angle(SERVO_DEPLOYED_ANGLE);
    hal_timer_delay_ms(1000);
    servo_set_parachute_angle(SERVO_ARMED_ANGLE);
}
