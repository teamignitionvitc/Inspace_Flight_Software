#ifndef LOGGER_H
#define LOGGER_H

#include "middleware/ipc.h"

void logger_init(void);
void logger_log_packet(const telemetry_packet_t *packet);

#endif // LOGGER_H
