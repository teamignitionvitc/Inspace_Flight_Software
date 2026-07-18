#include "ds3231.h"
#include "hal/hal_i2c.h"
#include "config/board_config.h"

// BCD conversion helpers
static uint8_t bcd_to_dec(uint8_t val) {
    return ((val & 0xF0) >> 4) * 10 + (val & 0x0F);
}

static uint8_t dec_to_bcd(uint8_t val) {
    return ((val / 10) << 4) | (val % 10);
}

bool ds3231_init(void) {
    // DS3231 doesn't have a WHO_AM_I register, but we can verify I2C communication by reading the seconds register
    uint8_t temp = 0;
    int result = hal_i2c_read_reg(ADDR_DS3231, 0x00, &temp, 1);
    return (result == 0);
}

bool ds3231_get_time(ds3231_time_t *time) {
    uint8_t buf[7];
    if (hal_i2c_read_reg(ADDR_DS3231, 0x00, buf, 7) != 0) {
        return false;
    }
    
    time->second = bcd_to_dec(buf[0] & 0x7F);
    time->minute = bcd_to_dec(buf[1] & 0x7F);
    time->hour   = bcd_to_dec(buf[2] & 0x3F); // Supports 24h format default
    time->day    = bcd_to_dec(buf[3] & 0x07);
    time->date   = bcd_to_dec(buf[4] & 0x3F);
    time->month  = bcd_to_dec(buf[5] & 0x1F);
    time->year   = bcd_to_dec(buf[6]);
    
    return true;
}

bool ds3231_set_time(const ds3231_time_t *time) {
    uint8_t buf[7];
    
    buf[0] = dec_to_bcd(time->second) & 0x7F;
    buf[1] = dec_to_bcd(time->minute) & 0x7F;
    buf[2] = dec_to_bcd(time->hour) & 0x3F; // Sets 24h format
    buf[3] = dec_to_bcd(time->day) & 0x07;
    buf[4] = dec_to_bcd(time->date) & 0x3F;
    buf[5] = dec_to_bcd(time->month) & 0x1F;
    buf[6] = dec_to_bcd(time->year);
    
    int result = hal_i2c_write_reg(ADDR_DS3231, 0x00, buf, 7);
    return (result == 0);
}
