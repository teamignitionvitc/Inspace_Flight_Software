#ifndef IPC_H
#define IPC_H

#include <stdint.h>
#include <stdbool.h>

// Unified Rocket Telemetry Packet (Structurally 4-byte aligned for Cortex-M0+)
typedef struct {
    uint32_t timestamp_ms;   // ms since boot (offset 0)
    uint8_t  state;          // Flight state (offset 4)
    uint8_t  flags;          // Flight status flags (offset 5)
    uint16_t seq;            // Sequence number (offset 6-7, 2-byte aligned)
    float    altitude;       // Kalman estimated altitude (meters, offset 8, 4-byte aligned)
    float    velocity;       // Kalman estimated velocity (m/s, offset 12)
    float    accel;          // Z-axis acceleration (g, offset 16)
    float    roll;           // Orientation Roll (degrees, offset 20)
    float    pitch;          // Orientation Pitch (degrees, offset 24)
    float    yaw;            // Orientation Yaw (degrees, offset 28)
    float    gps_lat;        // GPS Latitude (offset 32)
    float    gps_lon;        // GPS Longitude (offset 36)
    
    // Detailed Sensor Data
    float    bno_accel_x;    // offset 40
    float    bno_accel_y;    // offset 44
    float    bno_accel_z;    // offset 48
    float    bno_gyro_x;     // offset 52
    float    bno_gyro_y;     // offset 56
    float    bno_gyro_z;     // offset 60
    
    float    mpu_accel_x;    // offset 64
    float    mpu_accel_y;    // offset 68
    float    mpu_accel_z;    // offset 72
    float    mpu_gyro_x;     // offset 76
    float    mpu_gyro_y;     // offset 80
    float    mpu_gyro_z;     // offset 84
    
    float    bmp_press;      // offset 88
    float    bmp_temp;       // offset 92
    
    uint8_t  gps_sats;       // offset 96
    uint8_t  checksum;       // offset 97
    uint8_t  reserved[2];    // offset 98-99 (pads struct to 100 bytes, multiple of 4)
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
    CMD_REBOOT_SYSTEM,
    CMD_SWITCH_TO_PAD_MODE,
    CMD_SWITCH_TO_SAFE_MODE,
    CMD_WIPE_CACHE
} cmd_type_t;


typedef struct {
    cmd_type_t type;
    uint32_t arg;
} command_t;

typedef struct {
    uint32_t timestamp_ms;
    char message[48];
} event_msg_t;

void ipc_init(void);

// Telemetry Queue (Core 0 -> Core 1)
bool ipc_send_telemetry(const telemetry_packet_t *packet);
bool ipc_receive_telemetry(telemetry_packet_t *packet);

// Command Queue (Core 1 -> Core 0)
bool ipc_send_command(const command_t *cmd);
bool ipc_receive_command(command_t *cmd);

// Event Message Queue (Core 0 -> Core 1 for radio transmission)
bool ipc_send_event(const event_msg_t *event);
bool ipc_receive_event(event_msg_t *event);

#endif // IPC_H
