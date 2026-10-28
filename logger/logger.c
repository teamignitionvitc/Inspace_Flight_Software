#include "logger.h"
#include "drivers/sensors/sd_spi.h"
#include "flight/state_machine.h"
#include <stdio.h>

static bool sd_card_ok = false;

void logger_init(void) {
    sd_card_ok = sd_init();
    if (sd_card_ok) {
        printf("[Logger] SD Card initialized successfully.\n");
        // Write header sector (dummy file write)
        const char *header = "time,state,altitude,roll,pitch,yaw,lat,lon\r\n";
        sd_log_data("flight.csv", header);
    } else {
        printf("[Logger] SD Card unavailable or not present (logging bypassed).\n");
    }
}

void logger_log_packet(const telemetry_packet_t *packet) {
    if (!sd_card_ok || !packet) return;
    char csv_line[128];
    
    // Format: time,state,altitude,roll,pitch,yaw,lat,lon
    snprintf(csv_line, sizeof(csv_line), 
             "%.2f,%s,%.2f,%.2f,%.2f,%.2f,%.6f,%.6f\r\n",
             (float)packet->timestamp_ms / 1000.0f,
             state_machine_get_state_name((flight_state_t)packet->state),
             packet->altitude,
             packet->roll,
             packet->pitch,
             packet->yaw,
             packet->gps_lat,
             packet->gps_lon);
             
    sd_log_data("flight.csv", csv_line);
}
