#include "recovery.h"
#include "drivers/actuators/servo.h"
#include "config/mission_config.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include "hal/hal_uart.h"
#include "hal/hal_timer.h"
#include "hardware/gpio.h"
#include <stdio.h>

#ifndef RECOVERY_PULSE_DURATION_MS
#define RECOVERY_PULSE_DURATION_MS 3000 // 3.0s automatic thermal cutoff
#endif

static bool is_deployed = false;
static bool mosfet_active = false;
static uint32_t mosfet_fired_at_ms = 0;

void recovery_init(void) {
    // 1. Initialize local Recovery Trigger on GP3
    gpio_init(PIN_RECOVERY_MOSFET);
    gpio_set_dir(PIN_RECOVERY_MOSFET, GPIO_OUT);
    gpio_put(PIN_RECOVERY_MOSFET, 0); // Keep pin pulled firmly LOW (OFF)

    // 2. Initialize local Parachute Servo (GP6)
    servo_init();

    // 3. Ensure remote Power Stack MOSFET is disarmed at boot
    hal_uart_write(INTER_PICO_UART_INST, (const uint8_t*)"$DEPLOY,0\r\n", 11);

    is_deployed = false;
    mosfet_active = false;
    mosfet_fired_at_ms = 0;
}

void recovery_deploy_parachute(void) {
    is_deployed = true;
    mosfet_active = true;
    mosfet_fired_at_ms = hal_timer_get_ms();

    #if ENABLE_USB_DEBUG
    printf("[Recovery] !!! DEPLOYING PARACHUTE: Local GP3 HIGH + Servo + Remote Power Stack (GP2) MOSFET !!!\r\n");
    #endif

    // 1. Energize local Recovery Trigger on GP3 (Active HIGH)
    gpio_put(PIN_RECOVERY_MOSFET, 1);

    // 2. Actuate local parachute deployment servo (GP6)
    servo_set_parachute_angle(SERVO_DEPLOYED_ANGLE);
    
    // 3. Command Power Stack Pico to energize remote recovery MOSFET (GP2)
    for (int i = 0; i < 3; i++) {
        hal_uart_write(INTER_PICO_UART_INST, (const uint8_t*)"$DEPLOY,1\r\n", 11);
    }
}

void recovery_disarm(void) {
    is_deployed = false;
    mosfet_active = false;

    #if ENABLE_USB_DEBUG
    printf("[Recovery] Disarming recovery actuators (GP3 LOW + Servo Armed + Remote MOSFET LOW).\r\n");
    #endif

    // 1. De-energize local Recovery Trigger (GP3 LOW)
    gpio_put(PIN_RECOVERY_MOSFET, 0);

    // 2. Return servo to armed angle
    servo_set_parachute_angle(SERVO_ARMED_ANGLE);

    // 3. Command Power Stack Pico to turn off recovery MOSFET
    hal_uart_write(INTER_PICO_UART_INST, (const uint8_t*)"$DEPLOY,0\r\n", 11);
}

void recovery_update(uint32_t now_ms) {
    // Automatic thermal cutoff: protect e-match and battery by turning off gate after pulse duration
    if (mosfet_active && (now_ms - mosfet_fired_at_ms >= RECOVERY_PULSE_DURATION_MS)) {
        gpio_put(PIN_RECOVERY_MOSFET, 0);
        mosfet_active = false;
        #if ENABLE_USB_DEBUG
        printf("[Recovery] Local GP3 safety cutoff reached. Pin driven LOW.\r\n");
        #endif
    }
}

bool recovery_is_deployed(void) {
    return is_deployed;
}