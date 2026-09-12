#include "core_manager.h"
#include "middleware/ipc.h"
#include "logger/logger.h"
#include "telemetry/telemetry.h"
#include "hal/hal_uart.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include <stdio.h>

static volatile uint32_t core1_heartbeat_ms;

static void core1_entry(void) {
    logger_init();
    telemetry_init();
    
    printf("[Core 1] Background services started.\n");
    
    while (true) {
        core1_heartbeat_ms = to_ms_since_boot(get_absolute_time());

        // 1. Process Telemetry and Logging Queue
        telemetry_packet_t packet;
        if (ipc_receive_telemetry(&packet)) {
            // Send binary telemetry to LoRa radio
            telemetry_send(&packet);
            
            // Format and print ASCII debug to USB console
            gps_data_t gps_copy;
            gps_copy.latitude = packet.gps_lat;
            gps_copy.longitude = packet.gps_lon;
            gps_copy.altitude = 0.0f;
            gps_copy.sats_count = packet.gps_sats;
            gps_copy.fix = (packet.gps_sats > 0);
            
            telemetry_send_ascii_debug(&packet, &gps_copy);
            
            // Log to SD card
            #if ENABLE_SD_LOGGING
            logger_log_packet(&packet);
            #endif
        }
        
        // 2. Poll LoRa Radio for Ground Commands
        #if ENABLE_LORA
        while (hal_uart_has_data(LORA_UART_INST)) {
            char c = (char)hal_uart_read_char(LORA_UART_INST);
            command_t cmd = { CMD_NONE, 0 };
            
            if (c == 'a') cmd.type = CMD_ARM_SYSTEM;
            else if (c == 'd') cmd.type = CMD_DISARM_SYSTEM;
            else if (c == 't') cmd.type = CMD_SERVO_TEST;
            else if (c == 'c') cmd.type = CMD_SET_ALTITUDE_REF;
            else if (c == 'r') cmd.type = CMD_REBOOT_SYSTEM;
            else if (c == 's') cmd.type = CMD_STATUS;
            else if (c == 'p') cmd.type = CMD_PING;
            
            if (cmd.type != CMD_NONE) {
                ipc_send_command(&cmd);
            }
        }
        #endif
        
        // 3. Poll USB Console for Debug Commands
        int usb_char = getchar_timeout_us(0);
        if (usb_char != PICO_ERROR_TIMEOUT) {
            char c = (char)usb_char;
            command_t cmd = { CMD_NONE, 0 };
            
            if (c == 'a') cmd.type = CMD_ARM_SYSTEM;
            else if (c == 'd') cmd.type = CMD_DISARM_SYSTEM;
            else if (c == 't') cmd.type = CMD_SERVO_TEST;
            else if (c == 'c') cmd.type = CMD_SET_ALTITUDE_REF;
            else if (c == 'r') cmd.type = CMD_REBOOT_SYSTEM;
            else if (c == 's') cmd.type = CMD_STATUS;
            else if (c == 'p') cmd.type = CMD_PING;
            
            if (cmd.type != CMD_NONE) {
                ipc_send_command(&cmd);
            }
        }
        
        // Prevent starvation, run loop at roughly 200 Hz
        sleep_ms(5);
    }
}

void core_manager_init(void) {
    core1_heartbeat_ms = to_ms_since_boot(get_absolute_time());
    // Launch Core 1 entry function
    multicore_launch_core1(core1_entry);
}

uint32_t core_manager_last_heartbeat_ms(void) {
    return core1_heartbeat_ms;
}

bool core_manager_is_healthy(uint32_t now_ms, uint32_t timeout_ms) {
    return (uint32_t)(now_ms - core_manager_last_heartbeat_ms()) <= timeout_ms;
}
