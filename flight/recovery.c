#include "recovery.h"
#include "drivers/actuators/servo.h"
#include "config/mission_config.h"
#include <stdio.h>

void recovery_init(void) {
    servo_init();
}

void recovery_deploy_parachute(void) {
    printf("[Recovery] !!! DEPLOYING PARACHUTE !!!\n");
    servo_set_parachute_angle(SERVO_DEPLOYED_ANGLE);
}

void recovery_disarm(void) {
    printf("[Recovery] Disarming recovery actuators.\n");
    // Return servo to armed angle or lower load to save battery
    servo_set_parachute_angle(SERVO_ARMED_ANGLE);
}