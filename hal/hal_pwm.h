#ifndef HAL_PWM_H
#define HAL_PWM_H

void hal_pwm_init_servo(unsigned int pin);
void hal_pwm_set_servo_angle(unsigned int pin, float angle_deg);

#endif // HAL_PWM_H
