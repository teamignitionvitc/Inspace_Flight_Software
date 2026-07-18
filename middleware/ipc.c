#include "ipc.h"
#include "pico/util/queue.h"

static queue_t telemetry_queue;
static queue_t command_queue;

void ipc_init(void) {
    // Initialize telemetry queue: capacity of 16 packets
    queue_init(&telemetry_queue, sizeof(telemetry_packet_t), 16);
    
    // Initialize command queue: capacity of 8 commands
    queue_init(&command_queue, sizeof(command_t), 8);
}

bool ipc_send_telemetry(const telemetry_packet_t *packet) {
    return queue_try_add(&telemetry_queue, packet);
}

bool ipc_receive_telemetry(telemetry_packet_t *packet) {
    return queue_try_remove(&telemetry_queue, packet);
}

bool ipc_send_command(const command_t *cmd) {
    return queue_try_add(&command_queue, cmd);
}

bool ipc_receive_command(command_t *cmd) {
    return queue_try_remove(&command_queue, cmd);
}
