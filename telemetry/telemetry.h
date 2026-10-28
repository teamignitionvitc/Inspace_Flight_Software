#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "middleware/ipc.h"
#include "protocols/gps_nmea.h"

void telemetry_init(void);
void telemetry_reset_lora(void);
void telemetry_send(telemetry_packet_t *packet);
void telemetry_send_ascii_debug(const telemetry_packet_t *packet, const gps_data_t *gps);
void telemetry_send_ascii_event(uint32_t timestamp_ms, const char *event_msg);

#endif // TELEMETRY_H
