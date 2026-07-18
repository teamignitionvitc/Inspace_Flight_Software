#ifndef IPC_H
#define IPC_H

#include <stdint.h>
#include <stdbool.h>

// Unified Rocket Telemetry Packet (43 bytes)
typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;   // ms since boot
    uint8_t  state;          // Flight state
    float    altitude;       // Kalman estimated altitude (meters)
    float    velocity;       // Kalman estimated velocity (m/s)
    float    accel;          // Z-axis acceleration (g)
    float    roll;           // Orientation Roll (degrees)
    float    pitch;          // Orientation Pitch (degrees)
    float    yaw;            // Orientation Yaw (degrees)
    float    gps_lat;        // GPS Latitude
    float    gps_lon;        // GPS Longitude
    uint8_t  gps_sats;       // GPS Satellites count
    uint8_t  flags;          // Flight status flags (Armed, Deployed, etc.)
    uint16_t seq;            // Sequence number
    uint8_t  checksum;       // XOR checksum
} telemetry_packet_t;

// Command enum
typedef enum {
    CMD_NONE = 0,
    CMD_PING,
    CMD_STATUS,
    CMD_ARM_SYSTEM,
    CMD_DISARM_SYSTEM,
    CMD_SET_TIME,
    CMD_CALIBRATE_IMU,
    CMD_SET_ALTITUDE_REF,
    CMD_GPS_RESET,
    CMD_RADIO_RESET,
    CMD_START_LOGGING,
    CMD_STOP_LOGGING,
    CMD_TELEMETRY_ON,
    CMD_TELEMETRY_OFF,
    CMD_SET_TELEMETRY_RATE,
    CMD_ENABLE_SIMULATION,
    CMD_DISABLE_SIMULATION,
    CMD_SERVO_TEST,
    CMD_LED_TEST,
    CMD_SELF_TEST,
    CMD_CLEAR_FAULTS,
    CMD_REBOOT_SYSTEM
} cmd_type_t;

typedef struct {
    cmd_type_t type;
    uint32_t arg;
} command_t;

void ipc_init(void);

// Telemetry Queue (Core 0 -> Core 1)
bool ipc_send_telemetry(const telemetry_packet_t *packet);
bool ipc_receive_telemetry(telemetry_packet_t *packet);

// Command Queue (Core 1 -> Core 0)
bool ipc_send_command(const command_t *cmd);
bool ipc_receive_command(command_t *cmd);

#endif // IPC_H
