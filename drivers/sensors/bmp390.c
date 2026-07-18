#include "bmp390.h"
#include "hal/hal_i2c.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"
#include <math.h>

// Registers
#define REG_CHIP_ID      0x00
#define REG_ERR_REG      0x02
#define REG_STATUS       0x03
#define REG_DATA_0       0x04
#define REG_PWR_CTRL     0x1B
#define REG_OSR          0x1C
#define REG_ODR          0x1D
#define REG_CONFIG       0x1F
#define REG_CALIB_BASE   0x31

// Expected Chip ID
#define CHIP_ID_BMP390   0x60

static float p_reference = 101325.0f; // Default sea-level pressure in Pa

// Floating point calibration parameters
static float T1, T2, T3;
static float P1, P2, P3, P4, P5, P6, P7, P8, P9, P10, P11;

static bool read_calibration_data(void) {
    uint8_t calib[21];
    if (hal_i2c_read_reg(ADDR_BMP390, REG_CALIB_BASE, calib, 21) != 0) {
        return false;
    }

    // Parse raw calibration values
    uint16_t nvm_t1 = (uint16_t)(calib[0] | (calib[1] << 8));
    uint16_t nvm_t2 = (uint16_t)(calib[2] | (calib[3] << 8));
    int8_t   nvm_t3 = (int8_t)calib[4];
    int16_t  nvm_p1 = (int16_t)(calib[5] | (calib[6] << 8));
    int16_t  nvm_p2 = (int16_t)(calib[7] | (calib[8] << 8));
    int8_t   nvm_p3 = (int8_t)calib[9];
    int8_t   nvm_p4 = (int8_t)calib[10];
    uint16_t nvm_p5 = (uint16_t)(calib[11] | (calib[12] << 8));
    uint16_t nvm_p6 = (uint16_t)(calib[13] | (calib[14] << 8));
    int8_t   nvm_p7 = (int8_t)calib[15];
    int8_t   nvm_p8 = (int8_t)calib[16];
    int16_t  nvm_p9 = (int16_t)(calib[17] | (calib[18] << 8));
    int8_t   nvm_p10 = (int8_t)calib[19];
    int8_t   nvm_p11 = (int8_t)calib[20];

    // Compute float parameters
    T1 = (float)nvm_t1 * 256.0f;
    T2 = (float)nvm_t2 / 1073741824.0f;
    T3 = (float)nvm_t3 / 281474976710656.0f;
    P1 = ((float)nvm_p1 - 16384.0f) / 1048576.0f;
    P2 = ((float)nvm_p2 - 16384.0f) / 536870912.0f;
    P3 = (float)nvm_p3 / 4294967296.0f;
    P4 = (float)nvm_p4 / 137438953472.0f;
    P5 = (float)nvm_p5 * 8.0f;
    P6 = (float)nvm_p6 / 64.0f;
    P7 = (float)nvm_p7 / 256.0f;
    P8 = (float)nvm_p8 / 32768.0f;
    P9 = (float)nvm_p9 / 281474976710656.0f;
    P10 = (float)nvm_p10 / 281474976710656.0f;
    P11 = (float)nvm_p11 / 36893488147419103000.0f;

    return true;
}

bool bmp390_init(void) {
    uint8_t chip_id = 0;
    
    // 1. Read Chip ID to verify connection
    if (hal_i2c_read_reg(ADDR_BMP390, REG_CHIP_ID, &chip_id, 1) != 0 || chip_id != CHIP_ID_BMP390) {
        return false;
    }
    
    // 2. Read factory calibration parameters
    if (!read_calibration_data()) {
        return false;
    }
    
    // 3. Configure Over-Sampling Rates (OSR): 8x pressure, 2x temperature
    uint8_t osr = 0x03; // pressure 8x (0x03), temperature 2x (0x01)
    osr = (0x01 << 3) | 0x03; 
    hal_i2c_write_reg(ADDR_BMP390, REG_OSR, &osr, 1);
    
    // 4. Configure Output Data Rate (ODR): 100 Hz
    uint8_t odr = 0x00; // 200Hz / 2^0 = 200Hz (we will use 100Hz ODR which is 0x01)
    odr = 0x01;
    hal_i2c_write_reg(ADDR_BMP390, REG_ODR, &odr, 1);
    
    // 5. Configure IIR Filter coefficient
    uint8_t config_val = 0x02; // Filter coefficient 3
    hal_i2c_write_reg(ADDR_BMP390, REG_CONFIG, &config_val, 1);
    
    // 6. Set Mode to NORMAL (both pressure & temperature enabled)
    uint8_t pwr_ctrl = 0x33; // Press enable (0x01), Temp enable (0x02), Mode = NORMAL (0x30)
    hal_i2c_write_reg(ADDR_BMP390, REG_PWR_CTRL, &pwr_ctrl, 1);
    
    return true;
}

bool bmp390_read(bmp390_data_t *data) {
    uint8_t raw[6];
    if (hal_i2c_read_reg(ADDR_BMP390, REG_DATA_0, raw, 6) != 0) {
        return false;
    }
    
    uint32_t uncomp_press = (uint32_t)(raw[0] | (raw[1] << 8) | (raw[2] << 16));
    uint32_t uncomp_temp = (uint32_t)(raw[3] | (raw[4] << 8) | (raw[5] << 16));
    
    // Temperature compensation
    float pd1 = (float)uncomp_temp - T1;
    float pd2 = pd1 * T2;
    float comp_temp = pd2 + (pd1 * pd1) * T3;
    
    // Pressure compensation
    float pd1_p = P6 * comp_temp;
    float pd2_p = P7 * (comp_temp * comp_temp);
    float pd3_p = P8 * (comp_temp * comp_temp * comp_temp);
    float partial_out1 = P5 + pd1_p + pd2_p + pd3_p;
    
    pd1_p = P2 * comp_temp;
    pd2_p = P3 * (comp_temp * comp_temp);
    pd3_p = P4 * (comp_temp * comp_temp * comp_temp);
    float partial_out2 = (float)uncomp_press * (P1 + pd1_p + pd2_p + pd3_p);
    
    pd1_p = (float)uncomp_press * (float)uncomp_press;
    pd2_p = P9 + P10 * comp_temp;
    float pd3_p_res = pd1_p * pd2_p;
    float pd4_p = pd3_p_res + ((float)uncomp_press * (float)uncomp_press * (float)uncomp_press) * P11;
    
    float comp_press = partial_out1 + partial_out2 + pd4_p;
    
    data->temperature = comp_temp;
    data->pressure = comp_press;
    
    // Altitude calculation: relative altitude based on standard atmosphere model
    data->altitude = 44330.0f * (1.0f - powf(comp_press / p_reference, 0.1902949f));
    
    return true;
}

void bmp390_set_reference_pressure(float p_ref) {
    p_reference = p_ref;
}
