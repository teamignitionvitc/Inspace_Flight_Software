#include "state_recovery.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include <string.h>
#include <stdio.h>

#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (2 * 1024 * 1024) // 2MB default for RP2040
#endif

// Store recovery record in the last 4KB sector of flash memory
#define RECOVERY_FLASH_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define NUM_PAGES_PER_SECTOR (FLASH_SECTOR_SIZE / FLASH_PAGE_SIZE) // 16 pages

static int current_page_slot = -1;
static uint16_t current_seq = 0;

uint32_t state_recovery_crc32(const uint8_t *data, size_t length) {
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0xEDB88320;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

bool state_recovery_init(flight_recovery_record_t *recovered_out) {
    const uint8_t *flash_base = (const uint8_t *)(XIP_BASE + RECOVERY_FLASH_OFFSET);
    
    current_page_slot = -1;
    current_seq = 0;
    bool found_valid = false;
    flight_recovery_record_t latest_rec;

    // Scan all 16 page slots to find the record with highest sequence number
    for (int slot = 0; slot < (int)NUM_PAGES_PER_SECTOR; slot++) {
        const flight_recovery_record_t *rec = 
            (const flight_recovery_record_t *)(flash_base + (slot * FLASH_PAGE_SIZE));

        if (rec->magic == FLASH_RECOVERY_MAGIC && rec->version == FLASH_RECOVERY_VERSION) {
            // Verify CRC32 (calculate over all bytes except the trailing crc32 field)
            size_t data_len = offsetof(flight_recovery_record_t, crc32);
            uint32_t calculated_crc = state_recovery_crc32((const uint8_t*)rec, data_len);

            if (calculated_crc == rec->crc32) {
                if (!found_valid || (rec->sequence > current_seq)) {
                    found_valid = true;
                    current_seq = rec->sequence;
                    current_page_slot = slot;
                    memcpy(&latest_rec, rec, sizeof(flight_recovery_record_t));
                }
            }
        }
    }

    if (found_valid && recovered_out != NULL) {
        memcpy(recovered_out, &latest_rec, sizeof(flight_recovery_record_t));
        printf("[State Recovery] Valid session found in flash (Slot %d, Seq %u, State: %s, Alt: %.2fm, GroundRef: %.2fm)\n",
               current_page_slot, current_seq, state_machine_get_state_name((flight_state_t)latest_rec.state),
               latest_rec.last_altitude, latest_rec.ground_alt_ref);
        return true;
    }

    printf("[State Recovery] No prior recovery record found (Fresh clean boot).\n");
    return false;
}

bool state_recovery_is_in_flight(const flight_recovery_record_t *record) {
    if (!record || record->magic != FLASH_RECOVERY_MAGIC) return false;
    
    flight_state_t s = (flight_state_t)record->state;
    return (s == STATE_POWERED_ASCENT || 
            s == STATE_COAST || 
            s == STATE_APOGEE_DETECTED || 
            s == STATE_PAYLOAD_SEPARATION || 
            s == STATE_DESCENT);
}

bool state_recovery_save(const flight_recovery_record_t *record) {
    if (!record) return false;

    // Prepare 256-byte page buffer (padded with 0xFF)
    uint8_t page_buf[FLASH_PAGE_SIZE];
    memset(page_buf, 0xFF, FLASH_PAGE_SIZE);

    flight_recovery_record_t rec_to_write = *record;
    rec_to_write.magic = FLASH_RECOVERY_MAGIC;
    rec_to_write.version = FLASH_RECOVERY_VERSION;
    rec_to_write.sequence = ++current_seq;

    // Compute CRC32
    size_t data_len = offsetof(flight_recovery_record_t, crc32);
    rec_to_write.crc32 = state_recovery_crc32((const uint8_t*)&rec_to_write, data_len);

    memcpy(page_buf, &rec_to_write, sizeof(flight_recovery_record_t));

    // Determine target page slot in ring buffer
    int next_slot = (current_page_slot + 1) % NUM_PAGES_PER_SECTOR;

    // Critical section: lock out Core 1 and disable interrupts while touching flash
    multicore_lockout_start_blocking();
    uint32_t ints = save_and_disable_interrupts();

    // If wrapping around to slot 0, erase the 4KB sector first
    if (next_slot == 0) {
        flash_range_erase(RECOVERY_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    }

    // Program the 256-byte page
    uint32_t page_offset = RECOVERY_FLASH_OFFSET + (next_slot * FLASH_PAGE_SIZE);
    flash_range_program(page_offset, page_buf, FLASH_PAGE_SIZE);

    restore_interrupts(ints);
    multicore_lockout_end_blocking();

    current_page_slot = next_slot;
    return true;
}

bool state_recovery_wipe(void) {
    printf("[State Recovery] Unconditionally wiping non-volatile recovery flash sector (Offset 0x%08X)...\n",
           (unsigned int)RECOVERY_FLASH_OFFSET);
    
    multicore_lockout_start_blocking();
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(RECOVERY_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    restore_interrupts(ints);
    multicore_lockout_end_blocking();

    current_page_slot = -1;
    current_seq = 0;

    // Verify all bytes in flash are 0xFF
    const uint8_t *flash_base = (const uint8_t *)(XIP_BASE + RECOVERY_FLASH_OFFSET);
    bool verified_clean = true;
    for (size_t i = 0; i < FLASH_SECTOR_SIZE; i++) {
        if (flash_base[i] != 0xFF) {
            verified_clean = false;
            break;
        }
    }

    if (verified_clean) {
        printf("[State Recovery] Flash recovery cache 100%% verified clean (All 0xFF). System reset.\n");
    } else {
        printf("[State Recovery] WARNING: Flash sector verification mismatch after erase!\n");
    }

    return verified_clean;
}
