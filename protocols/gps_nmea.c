#include "gps_nmea.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define NMEA_BUF_SIZE 100

static char nmea_buffer[NMEA_BUF_SIZE];
static uint8_t nmea_idx = 0;
static bool collecting = false;

void gps_nmea_init(void) {
    nmea_idx = 0;
    collecting = false;
}

// Convert NMEA lat/lon format (DDMM.MMMM) to decimal degrees
static float nmea_to_dec(const char *str, char direction) {
    if (strlen(str) == 0) return 0.0f;
    
    float raw = strtof(str, NULL);
    int degrees = (int)(raw / 100.0f);
    float minutes = raw - (float)(degrees * 100.0f);
    float dec = (float)degrees + (minutes / 60.0f);
    
    if (direction == 'S' || direction == 'W') {
        dec = -dec;
    }
    
    return dec;
}

static bool parse_gga(char *line, gps_data_t *data) {
    // Expected format: $GPGGA,time,lat,N/S,lon,E/W,fix,sats,hdop,alt,M,...
    // Split by comma
    char *fields[20];
    int f_idx = 0;
    
    char *token = line;
    fields[f_idx++] = token;
    
    while (*line) {
        if (*line == ',') {
            *line = '\0';
            fields[f_idx++] = line + 1;
            if (f_idx >= 20) break;
        }
        line++;
    }
    
    if (f_idx < 10) return false;
    
    // Check if it is a GGA sentence
    if (strstr(fields[0], "GGA") == NULL) return false;
    
    // Fix status
    uint8_t fix_quality = (uint8_t)atoi(fields[6]);
    data->fix = (fix_quality > 0);
    
    if (data->fix) {
        data->latitude = nmea_to_dec(fields[2], fields[3][0]);
        data->longitude = nmea_to_dec(fields[4], fields[5][0]);
        data->sats_count = (uint8_t)atoi(fields[7]);
        data->altitude = strtof(fields[9], NULL);
        return true;
    }
    
    data->sats_count = 0;
    return false;
}

bool gps_nmea_parse_char(char c, gps_data_t *data) {
    if (c == '$') {
        nmea_idx = 0;
        collecting = true;
        nmea_buffer[nmea_idx++] = c;
        return false;
    }
    
    if (!collecting) return false;
    
    if (c == '\r' || c == '\n') {
        nmea_buffer[nmea_idx] = '\0';
        collecting = false;
        
        // Parse the complete sentence
        return parse_gga(nmea_buffer, data);
    }
    
    if (nmea_idx < NMEA_BUF_SIZE - 1) {
        nmea_buffer[nmea_idx++] = c;
    } else {
        // Buffer overflow, reset
        collecting = false;
        nmea_idx = 0;
    }
    
    return false;
}
