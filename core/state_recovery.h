#ifndef STATE_RECOVERY_H
#define STATE_RECOVERY_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "flight/state_machine.h"

#define FLASH_RECOVERY_MAGIC   0x52454356 // "RECV"
#define FLASH_RECOVERY_VERSION 1

// Structure stored in flash page (256 bytes page size, record is 48 bytes)
typedef struct __attribute__((packed)) {
    uint32_t magic;               // FLASH_RECOVERY_MAGIC
    uint16_t version;             // FLASH_RECOVERY_VERSION
    uint16_t sequence;            // Monotonic sequence counter
    uint8_t  state;               // flight_state_t
    uint8_t  armed;               // bool
    uint8_t  apogee_detected;     // bool
    uint8_t  parachute_deployed;  // bool
    float    ground_alt_ref;      // Launch pad ground altitude baseline (m)
    float    last_altitude;       // Most recent altitude estimate (m)
    float    max_altitude;        // Peak altitude reached (m)
    float    last_velocity;       // Most recent vertical velocity (m/s)
    uint32_t flight_time_ms;      // Time elapsed since launch (ms)
    uint32_t timestamp_ms;        // System timestamp before reset (ms)
    uint32_t crc32;               // CRC32 checksum for integrity verification
} flight_recovery_record_t;

// Initialize state recovery engine and check if a valid in-flight state exists
bool state_recovery_init(flight_recovery_record_t *recovered_out);

// Check if a recovered record indicates an active in-flight session
bool state_recovery_is_in_flight(const flight_recovery_record_t *record);

// Save current flight state to flash (uses wear-leveling page slots)
bool state_recovery_save(const flight_recovery_record_t *record);

// Erase the recovery flash sector (wipes cache and restarts from scratch)
bool state_recovery_wipe(void);

// Calculate CRC32 checksum
uint32_t state_recovery_crc32(const uint8_t *data, size_t length);

#endif // STATE_RECOVERY_H
