#include "logger.h"
#include "drivers/sensors/sd_spi.h"
#include "flight/state_machine.h"
#include <stdio.h>

void logger_init(void) {
    if (sd_init()) {
        printf("[Logger] SD Card initialized successfully.\n");
        // Write header sector (dummy file write)
        const char *header = "time,state,altitude,roll,pitch,yaw,lat,lon\r\n";
        sd_log_data("flight.csv", header);
    } else {
        printf("[Logger] ERROR: SD Card initialization failed.\n");
    }
}

void logger_log_packet(const telemetry_packet_t *packet) {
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
