#ifndef GPS_NMEA_H
#define GPS_NMEA_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float latitude;    // Decimal degrees
    float longitude;   // Decimal degrees
    float altitude;    // Meters
    uint8_t sats_count;
    bool fix;
} gps_data_t;

void gps_nmea_init(void);
bool gps_nmea_parse_char(char c, gps_data_t *data);

#endif // GPS_NMEA_H
