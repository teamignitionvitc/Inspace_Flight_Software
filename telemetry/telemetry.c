#include "telemetry.h"
#include "hal/hal_uart.h"
#include "hal/hal_gpio.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include "flight/state_machine.h"
#include <stdio.h>

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include <math.h>

static inline float clean_f(float val) {
    if (isnan(val) || isinf(val) || fabsf(val) > 50000.0f) return 0.0f;
    return val;
}

void telemetry_reset_lora(void) {
    #if ENABLE_LORA
    #if DIRECT_LORA_MODULE
    // Ensure pins are properly initialized
    gpio_init(PIN_LORA_M0);
    gpio_set_dir(PIN_LORA_M0, GPIO_OUT);

    gpio_init(PIN_LORA_M1);
    gpio_set_dir(PIN_LORA_M1, GPIO_OUT);

    gpio_init(PIN_LORA_AUX);
    gpio_set_dir(PIN_LORA_AUX, GPIO_IN);
    gpio_pull_up(PIN_LORA_AUX);

    // Keep UART TX and RX pulled high
    gpio_pull_up(PIN_LORA_TX);
    gpio_pull_up(PIN_LORA_RX);

    // 1. Enter Mode 3: Sleep / Deep Sleep / Configuration Mode (M0=1, M1=1)
    gpio_put(PIN_LORA_M0, 1);
    gpio_put(PIN_LORA_M1, 1);
    hal_timer_delay_ms(100);

    // 2. Send Ebyte hardware reset command in sleep mode (0xC4 0xC4 0xC4)
    // This forces the module's internal MCU to run a hardware reset
    const uint8_t reset_cmd[] = { 0xC4, 0xC4, 0xC4 };
    hal_uart_write(LORA_UART_INST, reset_cmd, 3);
    hal_timer_delay_ms(100);

    // 3. Flush any spurious bytes received during reset
    while (hal_uart_has_data(LORA_UART_INST)) {
        hal_uart_read_char(LORA_UART_INST);
    }

    // 4. Switch to Mode 0: Normal Transmission & Reception Mode (M0=0, M1=0)
    gpio_put(PIN_LORA_M0, 0);
    gpio_put(PIN_LORA_M1, 0);

    // 5. Wait for AUX to return HIGH (module self-check and RF calibration complete)
    uint32_t t_start = hal_timer_get_ms();
    while (!hal_gpio_read(PIN_LORA_AUX) && (hal_timer_get_ms() - t_start < 250)) {
        hal_timer_delay_ms(5);
    }
    #endif

    // Flush of UART FIFO
    while (hal_uart_has_data(LORA_UART_INST)) {
        hal_uart_read_char(LORA_UART_INST);
    }
    #endif
}

void telemetry_init(void) {
    telemetry_reset_lora();
}

void telemetry_send(telemetry_packet_t *packet) {
    #if ENABLE_LORA
    #if DIRECT_LORA_MODULE
    static uint32_t aux_stuck_count = 0;

    // If AUX is LOW (busy), wait up to 50ms for transceiver buffer to be ready.
    uint32_t start_wait = hal_timer_get_ms();
    while (!hal_gpio_read(PIN_LORA_AUX) && (hal_timer_get_ms() - start_wait < 50)) {
        sleep_us(100);
    }

    // If transceiver AUX is stuck LOW for multiple consecutive packets,
    // the module has likely suffered a serial buffer overflow or lockup.
    // Trigger an automatic recovery reset!
    if (!hal_gpio_read(PIN_LORA_AUX)) {
        aux_stuck_count++;
        if (aux_stuck_count >= 5) {
            telemetry_reset_lora();
            aux_stuck_count = 0;
        }
        // If it's only briefly busy (e.g. 1-2 frames), skip sending this frame to allow reception
        if (aux_stuck_count < 3) {
            return;
        }
    } else {
        aux_stuck_count = 0;
    }
    #endif

    // Compute XOR checksum over the packet except the checksum byte itself
    uint8_t checksum = 0;
    uint8_t *ptr = (uint8_t*)packet;
    for (size_t i = 0; i < sizeof(telemetry_packet_t) - 1; i++) {
        checksum ^= ptr[i];
    }
    packet->checksum = checksum;
    
    // Write packet to LoRa UART
    hal_uart_write(LORA_UART_INST, ptr, sizeof(telemetry_packet_t));
    #endif
}

void telemetry_send_ascii_debug(const telemetry_packet_t *packet, const gps_data_t *gps) {
    #if ENABLE_USB_DEBUG
    if (!packet) return;
    // Format state name
    const char *state_str = state_machine_get_state_name((flight_state_t)packet->state);
    
    // 1. Send Telemetry status: $T,timestamp,state,altitude_m,velocity_m,accel_g,flags
    printf("$T,%lu,%s,%.1f,%.2f,%.2f,%u", 
           (unsigned long)packet->timestamp_ms, 
           state_str, 
           clean_f(packet->altitude), 
           clean_f(packet->velocity), 
           clean_f(packet->accel), 
           packet->flags);
           
    // BNO data
    printf(",%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",
           clean_f(packet->roll), clean_f(packet->pitch), clean_f(packet->yaw),
           clean_f(packet->bno_accel_x), clean_f(packet->bno_accel_y), clean_f(packet->bno_accel_z),
           clean_f(packet->bno_gyro_x), clean_f(packet->bno_gyro_y), clean_f(packet->bno_gyro_z));
           
    // MPU data
    printf(",%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",
           clean_f(packet->mpu_accel_x), clean_f(packet->mpu_accel_y), clean_f(packet->mpu_accel_z),
           clean_f(packet->mpu_gyro_x), clean_f(packet->mpu_gyro_y), clean_f(packet->mpu_gyro_z));
           
    // BMP data
    printf(",%.1f,%.2f\r\n", clean_f(packet->bmp_press), clean_f(packet->bmp_temp));
           
    // 2. Send GPS status if fixed: $G,lat,lon,alt,sats
    if (gps && gps->fix) {
        printf("$G,%.6f,%.6f,%d,%u\r\n", 
               gps->latitude, 
               gps->longitude, 
               (int)gps->altitude, 
               gps->sats_count);
    }
    #endif
}

#include "middleware/ipc.h"
#include <string.h>

void telemetry_send_ascii_event(uint32_t timestamp_ms, const char *event_msg) {
    event_msg_t evt;
    evt.timestamp_ms = timestamp_ms;
    strncpy(evt.message, event_msg, sizeof(evt.message) - 1);
    evt.message[sizeof(evt.message) - 1] = '\0';
    ipc_send_event(&evt);
}
