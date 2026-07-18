#include "sd_spi.h"
#include "hal/hal_spi.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"
#include <string.h>

// SD commands
#define CMD0      0x00 // GO_IDLE_STATE
#define CMD8      0x08 // SEND_IF_COND
#define CMD16     0x10 // SET_BLOCKLEN
#define CMD24     0x18 // WRITE_BLOCK
#define CMD55     0x37 // APP_CMD
#define ACMD41    0x29 // SD_SEND_OP_COND

static uint32_t current_sector = 20000; // Start writing logs at sector 20000 (safe area)
static uint8_t sector_buffer[512];
static uint16_t buffer_index = 0;

static uint8_t sd_send_cmd(uint8_t cmd, uint32_t arg) {
    uint8_t packet[6];
    packet[0] = 0x40 | cmd;
    packet[1] = (uint8_t)(arg >> 24);
    packet[2] = (uint8_t)(arg >> 16);
    packet[3] = (uint8_t)(arg >> 8);
    packet[4] = (uint8_t)(arg);
    
    // Checksums for CMD0 and CMD8 are required; others can be dummy
    if (cmd == CMD0) {
        packet[5] = 0x95;
    } else if (cmd == CMD8) {
        packet[5] = 0x87;
    } else {
        packet[5] = 0x01;
    }
    
    hal_spi_select();
    
    // Write packet
    hal_spi_transfer(packet, NULL, 6);
    
    // Read response (up to 8 bytes delay)
    uint8_t res = 0xFF;
    for (int i = 0; i < 10; i++) {
        hal_spi_transfer(NULL, &res, 1);
        if (res != 0xFF) {
            break;
        }
    }
    
    return res;
}

bool sd_init(void) {
    hal_spi_init();
    
    // SD Card power-up sequence: send 80 clock cycles with CS high
    hal_spi_deselect();
    uint8_t dummy = 0xFF;
    for (int i = 0; i < 10; i++) {
        hal_spi_transfer(&dummy, NULL, 1);
    }
    
    // Put card in SPI mode: CMD0 (GO_IDLE_STATE)
    uint8_t res = sd_send_cmd(CMD0, 0);
    if (res != 0x01) {
        hal_spi_deselect();
        return false; // SD card did not enter idle state
    }
    
    // Send CMD8 to check voltage range (required for SDHC)
    res = sd_send_cmd(CMD8, 0x1AA);
    if (res == 0x01) {
        // Read remaining 4 bytes of CMD8 response
        uint8_t resp8[4];
        hal_spi_transfer(NULL, resp8, 4);
    }
    
    // Initialize card using ACMD41 in a loop
    int timeout = 500;
    while (timeout--) {
        sd_send_cmd(CMD55, 0);
        res = sd_send_cmd(ACMD41, 0x40000000); // Support High Capacity
        if (res == 0x00) {
            break;
        }
        hal_timer_delay_ms(2);
    }
    
    if (timeout <= 0) {
        hal_spi_deselect();
        return false; // Initialization timeout
    }
    
    // Set block length to 512 bytes (CMD16)
    sd_send_cmd(CMD16, 512);
    hal_spi_deselect();
    
    // Clear our RAM buffer
    memset(sector_buffer, 0, 512);
    buffer_index = 0;
    
    return true;
}

static bool sd_write_sector(uint32_t sector, const uint8_t *data) {
    hal_spi_select();
    
    // Send CMD24 (WRITE_BLOCK)
    uint8_t res = sd_send_cmd(CMD24, sector);
    if (res != 0x00) {
        hal_spi_deselect();
        return false;
    }
    
    // Send Start Block Token (0xFE)
    uint8_t token = 0xFE;
    hal_spi_transfer(&token, NULL, 1);
    
    // Write 512 bytes of data
    hal_spi_transfer(data, NULL, 512);
    
    // Send 2 CRC bytes (dummy)
    uint8_t crc[2] = {0xFF, 0xFF};
    hal_spi_transfer(crc, NULL, 2);
    
    // Read data response token
    uint8_t data_resp;
    hal_spi_transfer(NULL, &data_resp, 1);
    if ((data_resp & 0x1F) != 0x05) {
        hal_spi_deselect();
        return false; // Data rejected
    }
    
    // Wait for card write busy to end (busy is low MISO)
    uint8_t busy = 0x00;
    for (int i = 0; i < 50000; i++) {
        hal_spi_transfer(NULL, &busy, 1);
        if (busy == 0xFF) {
            break;
        }
    }
    
    hal_spi_deselect();
    return (busy == 0xFF);
}

bool sd_log_data(const char *filename, const char *line) {
    (void)filename; // Filename ignored for raw sector logging
    
    size_t len = strlen(line);
    if (len == 0) return true;
    
    // Append to sector buffer
    for (size_t i = 0; i < len; i++) {
        sector_buffer[buffer_index++] = (uint8_t)line[i];
        
        // If sector buffer is full, write it to SD Card
        if (buffer_index >= 512) {
            if (!sd_write_sector(current_sector, sector_buffer)) {
                return false;
            }
            current_sector++;
            memset(sector_buffer, 0, 512);
            buffer_index = 0;
        }
    }
    
    return true;
}
