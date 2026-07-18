#ifndef DS3231_H
#define DS3231_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint8_t second;
    uint8_t minute;
    uint8_t hour;
    uint8_t day;    // Day of week (1-7)
    uint8_t date;   // Day of month (1-31)
    uint8_t month;  // 1-12
    uint8_t year;   // 00-99 (represents 2000-2099)
} ds3231_time_t;

bool ds3231_init(void);
bool ds3231_get_time(ds3231_time_t *time);
bool ds3231_set_time(const ds3231_time_t *time);

#endif // DS3231_H
