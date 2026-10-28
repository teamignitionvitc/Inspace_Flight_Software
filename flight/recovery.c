#include "recovery.h"
#include "drivers/actuators/servo.h"
#include "config/mission_config.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include "hal/hal_uart.h"
#include <stdio.h>

void recovery_init(void) {
    servo_init();
    // Ensure power stack MOSFET is disarmed at boot
    hal_uart_write(INTER_PICO_UART_INST, (const uint8_t*)"$DEPLOY,0\r\n", 11);
}

void recovery_deploy_parachute(void) {
    #if ENABLE_USB_DEBUG
    printf("[Recovery] !!! DEPLOYING PARACHUTE (Local Servo + Remote Power Stack MOSFET) !!!\r\n");
    #endif
    // 1. Actuate local servo
    servo_set_parachute_angle(SERVO_DEPLOYED_ANGLE);
    
    // 2. Command Power Stack Pico to energize recovery MOSFET
    // Send command multiple times to ensure delivery across UART
    for (int i = 0; i < 3; i++) {
        hal_uart_write(INTER_PICO_UART_INST, (const uint8_t*)"$DEPLOY,1\r\n", 11);
    }
}

void recovery_disarm(void) {
    #if ENABLE_USB_DEBUG
    printf("[Recovery] Disarming recovery actuators (Local Servo + Remote MOSFET).\r\n");
    #endif
    // Return servo to armed angle
    servo_set_parachute_angle(SERVO_ARMED_ANGLE);

    // Command Power Stack Pico to turn off recovery MOSFET
    hal_uart_write(INTER_PICO_UART_INST, (const uint8_t*)"$DEPLOY,0\r\n", 11);
}