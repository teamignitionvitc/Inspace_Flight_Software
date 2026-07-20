#include "bmp390.h"
#include "hal/hal_i2c.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"
#include <math.h>
#include <stdio.h>

// Detected Barometer Type: 0 = None, 1 = BMP390, 2 = BME280/BMP280
static uint8_t detected_type = 0;
static uint8_t baro_addr = 0x76;

static float p_reference = 101325.0f; // Default sea-level pressure in Pa

// --- BMP390 Calibration Parameters ---
static float T1, T2, T3;
static float P1, P2, P3, P4, P5, P6, P7, P8, P9, P10, P11;

// --- BME280/BMP280 Calibration Parameters ---
static uint16_t bme_T1;
static int16_t  bme_T2, bme_T3;
static uint16_t bme_P1;
static int16_t  bme_P2, bme_P3, bme_P4, bme_P5, bme_P6, bme_P7, bme_P8, bme_P9;
static int32_t  bme_t_fine;

static bool read_bmp390_calibration_data(void) {
    uint8_t calib[21];
    if (hal_i2c_read_reg(baro_addr, 0x31, calib, 21) != 0) {
        return false;
    }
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
    uint8_t addresses[] = {0x76, 0x77};
    detected_type = 0;

    for (int i = 0; i < 2; i++) {
        uint8_t addr = addresses[i];
        
        // 1. Try BME280/BMP280 (Check Register 0xD0)
        if (hal_i2c_read_reg(addr, 0xD0, &chip_id, 1) == 0) {
            if (chip_id == 0x60 || chip_id == 0x58 || chip_id == 0x57 || chip_id == 0x56) {
                baro_addr = addr;
                detected_type = 2; // BME280/BMP280
                printf("[Sensor Init] Found BME280/BMP280 (ID: 0x%02X) at I2C address 0x%02X\r\n", chip_id, addr);
                break;
            }
        }
        
        // 2. Try BMP390 (Check Register 0x00)
        if (hal_i2c_read_reg(addr, 0x00, &chip_id, 1) == 0) {
            if (chip_id == 0x60) {
                baro_addr = addr;
                detected_type = 1; // BMP390
                printf("[Sensor Init] Found BMP390 (ID: 0x%02X) at I2C address 0x%02X\r\n", chip_id, addr);
                break;
            }
        }
    }

    if (detected_type == 0) {
        printf("[Sensor Init] ERROR: No BME280, BMP280, or BMP390 sensor detected on I2C bus.\r\n");
        return false;
    }

    if (detected_type == 1) {
        // Initialize BMP390 parameters
        if (!read_bmp390_calibration_data()) return false;
        
        uint8_t osr = (0x01 << 3) | 0x03; // Press 8x, Temp 2x
        hal_i2c_write_reg(baro_addr, 0x1C, &osr, 1);
        
        uint8_t odr = 0x01; // 100Hz ODR
        hal_i2c_write_reg(baro_addr, 0x1D, &odr, 1);
        
        uint8_t config_val = 0x02; // Filter coef 3
        hal_i2c_write_reg(baro_addr, 0x1F, &config_val, 1);
        
        uint8_t pwr_ctrl = 0x33; // Normal mode, both active
        hal_i2c_write_reg(baro_addr, 0x1B, &pwr_ctrl, 1);
    } 
    else if (detected_type == 2) {
        // 1. Soft Reset BME280/BMP280
        uint8_t reset_val = 0xB6;
        hal_i2c_write_reg(baro_addr, 0xE0, &reset_val, 1);
        hal_timer_delay_ms(20); // Wait for boot and calibration NVM loading
        
        // 2. Initialize BME280/BMP280 calibration parameters
        uint8_t calib[24];
        if (hal_i2c_read_reg(baro_addr, 0x88, calib, 24) != 0) {
            return false;
        }
        bme_T1 = (uint16_t)(calib[0] | (calib[1] << 8));
        bme_T2 = (int16_t)(calib[2] | (calib[3] << 8));
        bme_T3 = (int16_t)(calib[4] | (calib[5] << 8));
        bme_P1 = (uint16_t)(calib[6] | (calib[7] << 8));
        bme_P2 = (int16_t)(calib[8] | (calib[9] << 8));
        bme_P3 = (int16_t)(calib[10] | (calib[11] << 8));
        bme_P4 = (int16_t)(calib[12] | (calib[13] << 8));
        bme_P5 = (int16_t)(calib[14] | (calib[15] << 8));
        bme_P6 = (int16_t)(calib[16] | (calib[17] << 8));
        bme_P7 = (int16_t)(calib[18] | (calib[19] << 8));
        bme_P8 = (int16_t)(calib[20] | (calib[21] << 8));
        bme_P9 = (int16_t)(calib[22] | (calib[23] << 8));

        // 3. Configure BME280: ctrl_meas = Press oversample 8x, Temp oversample 2x, Normal mode (0x4F)
        uint8_t ctrl_meas = 0x4F;
        hal_i2c_write_reg(baro_addr, 0xF4, &ctrl_meas, 1);

        // Configure BME280: config = Filter coefficient 4 (0x08)
        uint8_t config_val = 0x08;
        hal_i2c_write_reg(baro_addr, 0xF5, &config_val, 1);
        
        // 4. Verify config write success
        uint8_t check_meas = 0, check_cfg = 0;
        hal_i2c_read_reg(baro_addr, 0xF4, &check_meas, 1);
        hal_i2c_read_reg(baro_addr, 0xF5, &check_cfg, 1);
        printf("[Sensor Init] BME280 readback: ctrl_meas=0x%02X (expected 0x4F), config=0x%02X (expected 0x08)\r\n", 
               check_meas, check_cfg);
    }

    return true;
}

bool bmp390_read(bmp390_data_t *data) {
    if (detected_type == 1) {
        // --- Read BMP390 ---
        uint8_t raw[6];
        if (hal_i2c_read_reg(baro_addr, 0x04, raw, 6) != 0) return false;
        
        uint32_t uncomp_press = (uint32_t)(raw[0] | (raw[1] << 8) | (raw[2] << 16));
        uint32_t uncomp_temp = (uint32_t)(raw[3] | (raw[4] << 8) | (raw[5] << 16));
        
        float pd1 = (float)uncomp_temp - T1;
        float pd2 = pd1 * T2;
        float comp_temp = pd2 + (pd1 * pd1) * T3;
        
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
        
        data->temperature = comp_temp;
        data->pressure = partial_out1 + partial_out2 + pd4_p;
        data->altitude = 44330.0f * (1.0f - powf(data->pressure / p_reference, 0.1902949f));
    } 
    else if (detected_type == 2) {
        // --- Read BME280/BMP280 ---
        uint8_t raw[6];
        if (hal_i2c_read_reg(baro_addr, 0xF7, raw, 6) != 0) return false;

        int32_t adc_P = (int32_t)(((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | ((uint32_t)raw[2] >> 4));
        int32_t adc_T = (int32_t)(((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | ((uint32_t)raw[5] >> 4));

        // Temperature Compensation
        float v1 = (((float)adc_T) / 16384.0f - ((float)bme_T1) / 1024.0f) * ((float)bme_T2);
        float v2 = ((((float)adc_T) / 131072.0f - ((float)bme_T1) / 8192.0f) *
                    (((float)adc_T) / 131072.0f - ((float)bme_T1) / 8192.0f)) * ((float)bme_T3);
        bme_t_fine = (int32_t)(v1 + v2);
        data->temperature = (v1 + v2) / 5120.0f;

        // Pressure Compensation
        float p1 = ((float)bme_t_fine / 2.0f) - 64000.0f;
        float p2 = p1 * p1 * ((float)bme_P6) / 32768.0f;
        p2 = p2 + p1 * ((float)bme_P5) * 2.0f;
        p2 = (p2 / 4.0f) + (((float)bme_P4) * 65536.0f);
        p1 = (((float)bme_P3) * p1 * p1 / 524288.0f + ((float)bme_P2) * p1) / 524288.0f;
        p1 = (1.0f + p1 / 32768.0f) * ((float)bme_P1);

        if (p1 == 0.0f) {
            data->pressure = 0.0f;
        } else {
            float p_val = 1048576.0f - (float)adc_P;
            p_val = (p_val - (p2 / 4096.0f)) * 6250.0f / p1;
            float p1_calc = ((float)bme_P9) * p_val * p_val / 2147483648.0f;
            float p2_calc = p_val * ((float)bme_P8) / 32768.0f;
            data->pressure = p_val + (p1_calc + p2_calc + ((float)bme_P7)) / 16.0f;
        }

        data->altitude = 44330.0f * (1.0f - powf(data->pressure / p_reference, 0.1902949f));
    } else {
        return false;
    }

    return true;
}

void bmp390_set_reference_pressure(float p_ref) {
    p_reference = p_ref;
}
