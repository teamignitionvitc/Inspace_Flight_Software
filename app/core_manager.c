#include "core_manager.h"
#include "middleware/ipc.h"
#include "logger/logger.h"
#include "telemetry/telemetry.h"
#include "hal/hal_uart.h"
#include "hal/hal_gpio.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "drivers/actuators/rgb_led.h"
#include "middleware/sensor_manager.h"
#include <string.h>
#include <stdio.h>

static volatile uint32_t core1_heartbeat_ms;
static volatile uint32_t lora_rx_byte_count = 0;
static volatile uint32_t lora_cmd_exec_count = 0;
static volatile char lora_last_rx_char = '\0';

bool parse_command_str(const char *str, command_t *cmd) {
    if (!str || !cmd) return false;

    
    // Skip leading whitespace and '$'
    while (*str == ' ' || *str == '\t' || *str == '$') str++;
    
    // Check for optional "CMD," prefix
    if (strncmp(str, "CMD,", 4) == 0 || strncmp(str, "cmd,", 4) == 0) {
        str += 4;
    }
    
    // Trim any spaces after prefix
    while (*str == ' ' || *str == '\t') str++;
    
    // Copy and uppercase
    char buf[32];
    size_t i = 0;
    while (str[i] && i < sizeof(buf) - 1) {
        char c = str[i];
        if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';
        buf[i] = c;
        i++;
    }
    buf[i] = '\0';
    
    // Strip trailing whitespace, CR, LF
    while (i > 0 && (buf[i-1] == ' ' || buf[i-1] == '\r' || buf[i-1] == '\n' || buf[i-1] == '\t')) {
        buf[--i] = '\0';
    }
    
    if (i == 0) return false;
    
    if (strcmp(buf, "A") == 0 || strcmp(buf, "ARM") == 0) {
        cmd->type = CMD_ARM_SYSTEM;
        return true;
    }
    if (strcmp(buf, "D") == 0 || strcmp(buf, "DISARM") == 0) {
        cmd->type = CMD_DISARM_SYSTEM;
        return true;
    }
    if (strcmp(buf, "T") == 0 || strcmp(buf, "SERVO") == 0 || strcmp(buf, "SERVO_TEST") == 0 || 
        strcmp(buf, "TEST") == 0 || strcmp(buf, "DEPLOY") == 0 || strcmp(buf, "REC") == 0 ||
        strcmp(buf, "F") == 0 || strcmp(buf, "FIRE") == 0 || strcmp(buf, "RECOVERY") == 0 || 
        strcmp(buf, "CHUTE") == 0) {
        cmd->type = CMD_SERVO_TEST;
        return true;
    }
    if (strcmp(buf, "C") == 0 || strcmp(buf, "CAL") == 0 || strcmp(buf, "CAL_ALT") == 0 || strcmp(buf, "CALIBRATE") == 0) {
        cmd->type = CMD_SET_ALTITUDE_REF;
        return true;
    }
    if (strcmp(buf, "R") == 0 || strcmp(buf, "REBOOT") == 0 || strcmp(buf, "RESET") == 0) {
        cmd->type = CMD_REBOOT_SYSTEM;
        return true;
    }
    if (strcmp(buf, "L") == 0 || strcmp(buf, "LORA") == 0 || strcmp(buf, "LORA_RESET") == 0 || strcmp(buf, "RADIO_RESET") == 0) {
        cmd->type = CMD_RADIO_RESET;
        return true;
    }
    if (strcmp(buf, "S") == 0 || strcmp(buf, "STATUS") == 0) {
        cmd->type = CMD_STATUS;
        return true;
    }
    if (strcmp(buf, "M") == 0 || strcmp(buf, "PAD") == 0 || strcmp(buf, "PAD_MODE") == 0 || strcmp(buf, "MODE_PAD") == 0) {
        cmd->type = CMD_SWITCH_TO_PAD_MODE;
        return true;
    }
    if (strcmp(buf, "X") == 0 || strcmp(buf, "SAFE") == 0 || strcmp(buf, "SAFE_MODE") == 0 || strcmp(buf, "MODE_SAFE") == 0) {
        cmd->type = CMD_SWITCH_TO_SAFE_MODE;
        return true;
    }
    if (strcmp(buf, "P") == 0 || strcmp(buf, "PING") == 0) {
        cmd->type = CMD_PING;
        return true;
    }
    if (strcmp(buf, "W") == 0 || strcmp(buf, "WIPE") == 0 || strcmp(buf, "CLEAR") == 0 || 
        strcmp(buf, "FORMAT") == 0 || strcmp(buf, "FORMAT_CACHE") == 0 || strcmp(buf, "RESET_CACHE") == 0) {
        cmd->type = CMD_WIPE_CACHE;
        return true;
    }

    
    return false;
}

static void core1_entry(void) {
    // Initialize Core 1 to safely pause during Core 0 flash erase/programming
    multicore_lockout_victim_init();

    #if ENABLE_SD_LOGGING
    logger_init();
    #endif
    telemetry_init();

    // Transmit an immediate boot beacon to Power Stack via Inter-Pico UART
    #if ENABLE_LORA
    const char *boot_beacon = "$S,0,SYSTEM_ONLINE_ARMED\r\n";
    hal_uart_write(LORA_UART_INST, (const uint8_t*)boot_beacon, 26);
    printf("[Core 1] Inter-Pico link online (UART1 on GP%d TX). Sent boot beacon.\r\n", PIN_INTER_PICO_TX);
    #endif
    
    // Command reception buffer
    static char cmd_buf[32];
    static size_t cmd_len = 0;
    static uint32_t last_char_time = 0;
    static uint32_t last_tx_log_time = 0;

    while (true) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        core1_heartbeat_ms = now;

        // 1. Process Event Queue (ACKs and status messages from Core 0 to LoRa downlink)
        event_msg_t evt;
        if (ipc_receive_event(&evt)) {
            char evt_buf[80];
            int evt_len = snprintf(evt_buf, sizeof(evt_buf), "$S,%lu,%s\r\n", 
                                   (unsigned long)evt.timestamp_ms, evt.message);
            if (evt_len > 0) {
                #if ENABLE_LORA
                #if DIRECT_LORA_MODULE
                // Wait for AUX high (idle) before transmitting event ACK
                uint32_t aux_start = to_ms_since_boot(get_absolute_time());
                while (!hal_gpio_read(PIN_LORA_AUX) && 
                       (to_ms_since_boot(get_absolute_time()) - aux_start < 50)) {
                    sleep_us(100);
                }
                #endif
                hal_uart_write(LORA_UART_INST, (const uint8_t*)evt_buf, evt_len);
                printf("[Core 1] Event downlinked to Power Stack: %s\r\n", evt.message);
                #endif
            }
            core1_heartbeat_ms = to_ms_since_boot(get_absolute_time());
        }

        // 2. Process Telemetry Queue (Binary telemetry packet transmission & SD logging)
        telemetry_packet_t packet;
        if (ipc_receive_telemetry(&packet)) {
            // Transmit binary packet over LoRa (telemetry_send checks AUX pin)
            #if ENABLE_LORA
            telemetry_send(&packet);
            if (now - last_tx_log_time >= 1000) {
                last_tx_log_time = now;
                printf("[Core 1 Inter-Pico TX] Transmitted 100B telemetry #%u on GP%d to Power Stack\r\n",
                       packet.seq, PIN_INTER_PICO_TX);
            }
            #endif
            core1_heartbeat_ms = to_ms_since_boot(get_absolute_time());

            // Log to SD card
            #if ENABLE_SD_LOGGING
            logger_log_packet(&packet);
            #endif
        }
        
        // 3. Poll LoRa Radio for Ground Commands with robust frame/delimiter buffer
        #if ENABLE_LORA
        while (hal_uart_has_data(LORA_UART_INST)) {
            char c = (char)hal_uart_read_char(LORA_UART_INST);
            last_char_time = to_ms_since_boot(get_absolute_time());
            lora_rx_byte_count++;
            lora_last_rx_char = c;

            // Delimiter characters immediately trigger command evaluation
            if (c == '\r' || c == '\n' || c == ';') {
                if (cmd_len > 0) {
                    cmd_buf[cmd_len] = '\0';
                    if (strncmp(cmd_buf, "$PWR", 4) == 0 || strncmp(cmd_buf, "$pwr", 4) == 0) {
                        sensor_manager_ingest_power_packet(cmd_buf);
                    } else {
                        command_t cmd = { CMD_NONE, 0 };
                        if (parse_command_str(cmd_buf, &cmd)) {
                            lora_cmd_exec_count++;
                            ipc_send_command(&cmd);
                        }
                    }
                    cmd_len = 0;
                }
            } else if (c >= 32 && c <= 126) {
                // Buffer printable ASCII characters
                if (cmd_len < sizeof(cmd_buf) - 1) {
                    cmd_buf[cmd_len++] = c;
                } else {
                    cmd_len = 0; // Reset buffer on overflow
                }
            }
        }

        // Timeout commit: If characters arrived but no delimiter arrived within 80ms,
        // commit and evaluate (allows single-key shortcut without requiring Enter)
        if (cmd_len > 0) {
            uint32_t elapsed = to_ms_since_boot(get_absolute_time()) - last_char_time;
            if (elapsed >= 80) {
                cmd_buf[cmd_len] = '\0';
                if (strncmp(cmd_buf, "$PWR", 4) == 0 || strncmp(cmd_buf, "$pwr", 4) == 0) {
                    sensor_manager_ingest_power_packet(cmd_buf);
                } else {
                    command_t cmd = { CMD_NONE, 0 };
                    if (parse_command_str(cmd_buf, &cmd)) {
                        lora_cmd_exec_count++;
                        ipc_send_command(&cmd);
                    }
                }
                cmd_len = 0;
            }
        }
        #endif
        
        // Prevent starvation, run loop at ~200 Hz
        sleep_ms(5);
    }
}

void core_manager_init(void) {
    core1_heartbeat_ms = to_ms_since_boot(get_absolute_time());
    // Launch Core 1 entry function
    multicore_launch_core1(core1_entry);
}

uint32_t core_manager_get_lora_rx_bytes(void) {
    return lora_rx_byte_count;
}

uint32_t core_manager_get_lora_cmd_count(void) {
    return lora_cmd_exec_count;
}

char core_manager_get_last_rx_char(void) {
    return lora_last_rx_char;
}


uint32_t core_manager_last_heartbeat_ms(void) {
    return core1_heartbeat_ms;
}

bool core_manager_is_healthy(uint32_t now_ms, uint32_t timeout_ms) {
    uint32_t last = core_manager_last_heartbeat_ms();
    if (now_ms <= last) {
        return true; // Core 1 timestamp is at or ahead of now_ms — completely healthy
    }
    return (now_ms - last) <= timeout_ms;
}
