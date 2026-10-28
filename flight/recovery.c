#include "recovery.h"
#include "drivers/actuators/servo.h"
#include "config/mission_config.h"
#include "config/feature_config.h"
#include <stdio.h>

void recovery_init(void) {
    servo_init();
}

void recovery_deploy_parachute(void) {
    #if ENABLE_USB_DEBUG
    printf("[Recovery] !!! DEPLOYING PARACHUTE !!!\r\n");
    #endif
    servo_set_parachute_angle(SERVO_DEPLOYED_ANGLE);
}

void recovery_disarm(void) {
    #if ENABLE_USB_DEBUG
    printf("[Recovery] Disarming recovery actuators.\r\n");
    #endif
    // Return servo to armed angle or lower load to save battery
    servo_set_parachute_angle(SERVO_ARMED_ANGLE);
}