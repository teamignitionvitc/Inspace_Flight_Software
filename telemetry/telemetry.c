#include "telemetry.h"
#include "hal/hal_uart.h"
#include "hal/hal_gpio.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include "flight/state_machine.h"
#include <stdio.h>

void telemetry_init(void) {
    // Stub - UART is initialized in sensor_manager
}

void telemetry_send(telemetry_packet_t *packet) {
    #if ENABLE_LORA
    // If AUX is LOW (busy), wait up to 50ms for transceiver buffer to be ready
    uint32_t start_wait = hal_timer_get_ms();
    while (!hal_gpio_read(PIN_LORA_AUX) && (hal_timer_get_ms() - start_wait < 50)) {
        sleep_us(100);
    }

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
    // Format state name
    const char *state_str = state_machine_get_state_name((flight_state_t)packet->state);
    
    // 1. Send Telemetry status: $T,timestamp,state,altitude_m,velocity_m,accel_g,flags
    printf("$T,%lu,%s,%.1f,%.2f,%.2f,%u\r\n", 
           (unsigned long)packet->timestamp_ms, 
           state_str, 
           packet->altitude, 
           packet->velocity, 
           packet->accel, 
           packet->flags);
           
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

void telemetry_send_ascii_event(uint32_t timestamp_ms, const char *event_msg) {
    #if ENABLE_USB_DEBUG
    // 3. Send event: $S,timestamp,message
    printf("$S,%lu,%s\r\n", (unsigned long)timestamp_ms, event_msg);
    #endif
    
    #if ENABLE_LORA
    // If AUX is LOW (busy), wait up to 50ms
    uint32_t start_wait = hal_timer_get_ms();
    while (!hal_gpio_read(PIN_LORA_AUX) && (hal_timer_get_ms() - start_wait < 50)) {
        sleep_us(100);
    }

    char buf[128];
    int len = snprintf(buf, sizeof(buf), "$S,%lu,%s\r\n", (unsigned long)timestamp_ms, event_msg);
    if (len > 0) {
        hal_uart_write(LORA_UART_INST, (const uint8_t*)buf, len);
    }
    #endif
}
