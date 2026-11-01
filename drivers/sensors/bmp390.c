#include "bmp390.h"
#include "hal/hal_i2c.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"

#include <math.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>


// ============================================================
// DETECTION
// ============================================================
//
// 0 = None
// 1 = BMP390
// 2 = BME280/BMP280
// ============================================================

static uint8_t detected_type = 0;
static uint8_t baro_addr = 0x76;


// ============================================================
// PRESSURE REFERENCE
// ============================================================

static float p_reference = 101325.0f;


// ============================================================
// BMP390 CALIBRATION
// ============================================================

static float T1, T2, T3;
static float P1, P2, P3, P4, P5, P6;
static float P7, P8, P9, P10, P11;


// ============================================================
// BME280 / BMP280 CALIBRATION
// ============================================================

static uint16_t bme_T1;
static int16_t  bme_T2;
static int16_t  bme_T3;

static uint16_t bme_P1;
static int16_t  bme_P2;
static int16_t  bme_P3;
static int16_t  bme_P4;
static int16_t  bme_P5;
static int16_t  bme_P6;
static int16_t  bme_P7;
static int16_t  bme_P8;
static int16_t  bme_P9;

static int32_t bme_t_fine;


// ============================================================
// BMP390 STATE MACHINE
// ============================================================

typedef enum
{
    BMP390_STATE_IDLE = 0,
    BMP390_STATE_MEASURING

} bmp390_state_t;


static bmp390_state_t bmp390_state =
    BMP390_STATE_IDLE;


// ============================================================
// BMP390 CALIBRATION
// ============================================================

static bool read_bmp390_calibration_data(void)
{
    uint8_t calib[21];


    if (hal_i2c_read_reg(
            baro_addr,
            0x31,
            calib,
            21) != 0)
    {
        return false;
    }

    // --------------------------------------------------------
    // Temperature calibration
    // --------------------------------------------------------

    uint16_t nvm_t1 =
        (uint16_t)(
            calib[0] |
            ((uint16_t)calib[1] << 8)
        );


    uint16_t nvm_t2 =
        (uint16_t)(
            calib[2] |
            ((uint16_t)calib[3] << 8)
        );


    int8_t nvm_t3 =
        (int8_t)calib[4];


    // --------------------------------------------------------
    // Pressure calibration
    // --------------------------------------------------------

    int16_t nvm_p1 =
        (int16_t)(
            calib[5] |
            ((uint16_t)calib[6] << 8)
        );


    int16_t nvm_p2 =
        (int16_t)(
            calib[7] |
            ((uint16_t)calib[8] << 8)
        );


    int8_t nvm_p3 =
        (int8_t)calib[9];


    int8_t nvm_p4 =
        (int8_t)calib[10];


    uint16_t nvm_p5 =
        (uint16_t)(
            calib[11] |
            ((uint16_t)calib[12] << 8)
        );


    uint16_t nvm_p6 =
        (uint16_t)(
            calib[13] |
            ((uint16_t)calib[14] << 8)
        );


    int8_t nvm_p7 =
        (int8_t)calib[15];


    int8_t nvm_p8 =
        (int8_t)calib[16];


    int16_t nvm_p9 =
        (int16_t)(
            calib[17] |
            ((uint16_t)calib[18] << 8)
        );


    int8_t nvm_p10 =
        (int8_t)calib[19];


    int8_t nvm_p11 =
        (int8_t)calib[20];


    // ========================================================
    // BMP390 calibration scaling
    // ========================================================
    //
    // IMPORTANT:
    //
    // T1 = NVM_T1 / 2^-8
    //    = NVM_T1 * 256
    //
    // ========================================================

    T1 =
        (float)nvm_t1 *
        256.0f;


    T2 =
        (float)nvm_t2 /
        1073741824.0f;       // 2^30


    T3 =
        (float)nvm_t3 /
        281474976710656.0f; // 2^48


    P1 =
        ((float)nvm_p1 - 16384.0f) /
        1048576.0f;         // 2^20


    P2 =
        ((float)nvm_p2 - 16384.0f) /
        536870912.0f;       // 2^29


    P3 =
        (float)nvm_p3 /
        4294967296.0f;      // 2^32


    P4 =
        (float)nvm_p4 /
        137438953472.0f;    // 2^37


    P5 =
        (float)nvm_p5 *
        8.0f;


    P6 =
        (float)nvm_p6 /
        64.0f;


    P7 =
        (float)nvm_p7 /
        256.0f;


    P8 =
        (float)nvm_p8 /
        32768.0f;


    P9 =
        (float)nvm_p9 /
        281474976710656.0f;


    P10 =
        (float)nvm_p10 /
        281474976710656.0f;


    P11 =
        (float)nvm_p11 /
        36893488147419103000.0f;

    return true;
}


// ============================================================
// INITIALIZATION
// ============================================================

bool bmp390_init(void)
{
    uint8_t chip_id = 0;

    uint8_t addresses[] =
    {
        0x77,
        0x76
    };


    detected_type = 0;

    bmp390_state =
        BMP390_STATE_IDLE;


    // ========================================================
    // DETECTION
    // ========================================================

    for (int i = 0; i < 2; i++)
    {
        uint8_t addr =
            addresses[i];


        // ----------------------------------------------------
        // Try BMP390 / BMP388 first
        // ----------------------------------------------------

        chip_id = 0;

        if (hal_i2c_read_reg(
                addr,
                0x00,
                &chip_id,
                1) == 0)
        {
            if (chip_id == 0x60 || chip_id == 0x50 || chip_id == 0x61)
            {
                baro_addr =
                    addr;

                detected_type =
                    1;


                printf(
                    "[Sensor Init] Found BMP390/BMP388 "
                    "(ID: 0x%02X) at I2C address "
                    "0x%02X\r\n",
                    chip_id,
                    addr
                );

                break;
            }
        }


        // ----------------------------------------------------
        // Try BME280 / BMP280
        // ----------------------------------------------------

        chip_id = 0;

        if (hal_i2c_read_reg(
                addr,
                0xD0,
                &chip_id,
                1) == 0)
        {
            if (chip_id == 0x60 ||
                chip_id == 0x58 ||
                chip_id == 0x57 ||
                chip_id == 0x56)
            {
                baro_addr =
                    addr;

                detected_type =
                    2;


                printf(
                    "[Sensor Init] Found "
                    "BME280/BMP280 "
                    "(ID: 0x%02X) at I2C address "
                    "0x%02X\r\n",
                    chip_id,
                    addr
                );

                break;
            }
        }
    }


    // ========================================================
    // NO SENSOR
    // ========================================================

    if (detected_type == 0)
    {
        printf(
            "[Sensor Init] ERROR: No BME280, "
            "BMP280, or BMP390 sensor detected.\r\n"
        );

        return false;
    }


    // ========================================================
    // BMP390
    // ========================================================

    if (detected_type == 1)
    {
        uint8_t reset_val =
            0xB6;


        // ----------------------------------------------------
        // Soft reset
        // ----------------------------------------------------

        if (hal_i2c_write_reg(
                baro_addr,
                0x7E,
                &reset_val,
                1) != 0)
        {
            printf(
                "[Sensor Init] BMP390 reset failed\r\n"
            );

            return false;
        }


        /*
         * Reset is only during initialization.
         * This does NOT affect the runtime flight loop.
         */

        hal_timer_delay_ms(10);


        // ----------------------------------------------------
        // Verify chip ID
        // ----------------------------------------------------

        chip_id = 0;

        if (hal_i2c_read_reg(
                baro_addr,
                0x00,
                &chip_id,
                1) != 0)
        {
            return false;
        }


        if (chip_id != 0x60 && chip_id != 0x50 && chip_id != 0x61)
        {
            printf(
                "[Sensor Init] BMP390 ID mismatch: "
                "0x%02X\r\n",
                chip_id
            );

            return false;
        }


        // ----------------------------------------------------
        // Calibration
        // ----------------------------------------------------

        if (!read_bmp390_calibration_data())
        {
            printf(
                "[Sensor Init] BMP390 calibration "
                "read failed\r\n"
            );

            return false;
        }


        // ----------------------------------------------------
        // OSR
        //
        // Temperature = 2x
        // Pressure    = 8x
        //
        // 001 << 3 | 011 = 0x0B
        // ----------------------------------------------------

        uint8_t osr =
            0x0B;


        if (hal_i2c_write_reg(
                baro_addr,
                0x1C,
                &osr,
                1) != 0)
        {
            return false;
        }


        // ----------------------------------------------------
        // ODR
        //
        // 100 Hz
        // ----------------------------------------------------

        uint8_t odr =
            0x02;


        if (hal_i2c_write_reg(
                baro_addr,
                0x1D,
                &odr,
                1) != 0)
        {
            return false;
        }


        // ----------------------------------------------------
        // IIR filter
        //
        // Coefficient = 3
        // ----------------------------------------------------

        uint8_t config_val =
            0x00;


        if (hal_i2c_write_reg(
                baro_addr,
                0x1F,
                &config_val,
                1) != 0)
        {
            return false;
        }


        // ----------------------------------------------------
        // Enable pressure + temperature
        // Keep sensor in SLEEP mode initially
        //
        // Measurements will be triggered automatically
        // at the end of every bmp390_read() call.
        // ----------------------------------------------------

        uint8_t pwr_ctrl =
            0x03;


        if (hal_i2c_write_reg(
                baro_addr,
                0x1B,
                &pwr_ctrl,
                1) != 0)
        {
            return false;
        }


        // ----------------------------------------------------
        // Read back configuration
        // ----------------------------------------------------

        uint8_t check_osr = 0;
        uint8_t check_odr = 0;
        uint8_t check_cfg = 0;
        uint8_t check_pwr = 0;


        if (hal_i2c_read_reg(
                baro_addr,
                0x1C,
                &check_osr,
                1) != 0)
        {
            return false;
        }


        if (hal_i2c_read_reg(
                baro_addr,
                0x1D,
                &check_odr,
                1) != 0)
        {
            return false;
        }


        if (hal_i2c_read_reg(
                baro_addr,
                0x1F,
                &check_cfg,
                1) != 0)
        {
            return false;
        }


        if (hal_i2c_read_reg(
                baro_addr,
                0x1B,
                &check_pwr,
                1) != 0)
        {
            return false;
        }


        printf(
            "[Sensor Init] BMP390 config: "
            "OSR=0x%02X ODR=0x%02X "
            "CONFIG=0x%02X PWR=0x%02X\r\n",
            check_osr,
            check_odr,
            check_cfg,
            check_pwr
        );


        if (check_osr != 0x0B ||
            check_odr != 0x02 ||
            check_cfg != 0x00)
        {
            printf(
                "[Sensor Init] BMP390 configuration "
                "readback mismatch (PWR_CTRL read: 0x%02X)\r\n",
                check_pwr
            );

            return false;
        }


        printf(
            "[Sensor Init] BMP390 initialization complete\r\n"
        );
    }


    // ========================================================
    // BME280 / BMP280
    // ========================================================

    else if (detected_type == 2)
    {
        // ----------------------------------------------------
        // Reset
        // ----------------------------------------------------

        uint8_t reset_val =
            0xB6;


        if (hal_i2c_write_reg(
                baro_addr,
                0xE0,
                &reset_val,
                1) != 0)
        {
            return false;
        }


        hal_timer_delay_ms(20);


        // ----------------------------------------------------
        // Calibration
        // ----------------------------------------------------

        uint8_t calib[24];


        if (hal_i2c_read_reg(
                baro_addr,
                0x88,
                calib,
                24) != 0)
        {
            return false;
        }


        bme_T1 =
            (uint16_t)(
                calib[0] |
                ((uint16_t)calib[1] << 8)
            );


        bme_T2 =
            (int16_t)(
                calib[2] |
                ((uint16_t)calib[3] << 8)
            );


        bme_T3 =
            (int16_t)(
                calib[4] |
                ((uint16_t)calib[5] << 8)
            );


        bme_P1 =
            (uint16_t)(
                calib[6] |
                ((uint16_t)calib[7] << 8)
            );


        bme_P2 =
            (int16_t)(
                calib[8] |
                ((uint16_t)calib[9] << 8)
            );


        bme_P3 =
            (int16_t)(
                calib[10] |
                ((uint16_t)calib[11] << 8)
            );


        bme_P4 =
            (int16_t)(
                calib[12] |
                ((uint16_t)calib[13] << 8)
            );


        bme_P5 =
            (int16_t)(
                calib[14] |
                ((uint16_t)calib[15] << 8)
            );


        bme_P6 =
            (int16_t)(
                calib[16] |
                ((uint16_t)calib[17] << 8)
            );


        bme_P7 =
            (int16_t)(
                calib[18] |
                ((uint16_t)calib[19] << 8)
            );


        bme_P8 =
            (int16_t)(
                calib[20] |
                ((uint16_t)calib[21] << 8)
            );


        bme_P9 =
            (int16_t)(
                calib[22] |
                ((uint16_t)calib[23] << 8)
            );


        // ----------------------------------------------------
        // ctrl_meas
        //
        // Temp = 2x
        // Pressure = 8x
        // Normal mode
        //
        // 0x4F
        // ----------------------------------------------------

        uint8_t ctrl_meas =
            0x4F;


        if (hal_i2c_write_reg(
                baro_addr,
                0xF4,
                &ctrl_meas,
                1) != 0)
        {
            return false;
        }


        // ----------------------------------------------------
        // config
        //
        // IIR coefficient = 4
        // ----------------------------------------------------

        uint8_t config_val =
            0x08;


        if (hal_i2c_write_reg(
                baro_addr,
                0xF5,
                &config_val,
                1) != 0)
        {
            return false;
        }


        // ----------------------------------------------------
        // Verify
        // ----------------------------------------------------

        uint8_t check_meas = 0;
        uint8_t check_cfg = 0;


        if (hal_i2c_read_reg(
                baro_addr,
                0xF4,
                &check_meas,
                1) != 0)
        {
            return false;
        }


        if (hal_i2c_read_reg(
                baro_addr,
                0xF5,
                &check_cfg,
                1) != 0)
        {
            return false;
        }


        printf(
            "[Sensor Init] BME280/BMP280 readback: "
            "ctrl_meas=0x%02X expected=0x4F, "
            "config=0x%02X expected=0x08\r\n",
            check_meas,
            check_cfg
        );


        if (check_meas != 0x4F ||
            check_cfg != 0x08)
        {
            printf(
                "[Sensor Init] BME280/BMP280 "
                "configuration failed\r\n"
            );

            return false;
        }
    }


    return true;
}


// ============================================================
// START BMP390 FORCED MEASUREMENT
// ============================================================
//
// NON-BLOCKING.
//
// Starts conversion and immediately returns.
//
// ============================================================

bool bmp390_start_measurement(void)
{
    if (detected_type != 1)
        return false;

    uint8_t pwr_ctrl = 0x13;

    return hal_i2c_write_reg(
        baro_addr,
        0x1B,
        &pwr_ctrl,
        1) == 0;
}


// ============================================================
// CHECK BMP390 DATA READY
// ============================================================
//
// NON-BLOCKING.
//
// ============================================================

bool bmp390_data_ready(void)
{
    if (detected_type != 1)
        return false;


    uint8_t status =
        0;


    if (hal_i2c_read_reg(
            baro_addr,
            0x03,
            &status,
            1) != 0)
    {
        return false;
    }


    /*
     * STATUS:
     *
     * bit 5 = pressure data ready
     * bit 6 = temperature data ready
     */


    return ((status & 0x60) == 0x60);
}


// ============================================================
// READ + COMPENSATE
// ============================================================
//
// IMPORTANT:
//
// This function DOES NOT:
//
// - start measurement
// - wait
// - delay
// - poll
//
// It only reads a completed conversion.
//
// ============================================================

bool bmp390_read(bmp390_data_t *data)
{
    if (data == NULL)
        return false;

    if (detected_type == 1)
    {
        uint8_t raw[6];


        // ----------------------------------------------------
        // Read raw pressure + temperature
        // ----------------------------------------------------

        if (hal_i2c_read_reg(
                baro_addr,
                0x04,
                raw,
                6) != 0)
        {
            return false;
        }


        // ----------------------------------------------------
        // Raw pressure
        // ----------------------------------------------------

        uint32_t uncomp_press =
            ((uint32_t)raw[0]) |
            ((uint32_t)raw[1] << 8) |
            ((uint32_t)raw[2] << 16);


        // ----------------------------------------------------
        // Raw temperature
        // ----------------------------------------------------

        uint32_t uncomp_temp =
            ((uint32_t)raw[3]) |
            ((uint32_t)raw[4] << 8) |
            ((uint32_t)raw[5] << 16);


        // ====================================================
        // TEMPERATURE COMPENSATION
        // ====================================================
        float pd1 =
            (float)uncomp_temp - T1;

        float pd2 =
            pd1 * T2;

        float t_lin =
            pd2 +
            (pd1 * pd1) * T3;

        float comp_temp = t_lin;

        float temp_sq =
            t_lin * t_lin;

        float temp_cu =
            temp_sq * t_lin;

        float pd1_p =
            P6 * t_lin;

        float pd2_p =
            P7 * temp_sq;

        float pd3_p =
            P8 * temp_cu;


        float partial_out1 =
            P5 +
            pd1_p +
            pd2_p +
            pd3_p;


        pd1_p =
            P2 *
            t_lin;

        pd2_p =
            P3 *
            temp_sq;

        pd3_p =
            P4 *
            temp_cu;


        float partial_out2 =
            (float)uncomp_press *
            (
                P1 +
                pd1_p +
                pd2_p +
                pd3_p
            );


        // ----------------------------------------------------
        // Higher-order pressure compensation
        // ----------------------------------------------------

        float press =
            (float)uncomp_press;


        float press_sq =
            press *
            press;


        float press_cu =
            press_sq *
            press;


        float pd2_res =
            P9 +
            P10 *
            t_lin;


        float pd3_res =
            press_sq *
            pd2_res;


        float pd4_res =
            pd3_res +
            press_cu *
            P11;


        // ----------------------------------------------------
        // Final pressure
        // ----------------------------------------------------

        float pressure =
            partial_out1 +
            partial_out2 +
            pd4_res;


        // ====================================================
        // OUTPUT
        // ====================================================

        data->temperature =
            comp_temp;


        data->pressure =
            pressure;


        // ====================================================
        // ALTITUDE
        // ====================================================

        if (pressure > 0.0f &&
            p_reference > 0.0f)
        {
            data->altitude =
                44330.0f *
                (
                    1.0f -
                    powf(
                        pressure /
                        p_reference,
                        0.1902949f
                    )
                );
        }
        else
        {
            data->altitude =
                0.0f;
        }


        // ----------------------------------------------------
        // Trigger NEXT measurement (Forced Mode)
        // 
        // By triggering the next conversion now, it will be
        // ready by the time the flight loop calls read() again
        // 10ms from now (since 8x/2x OS takes ~6.5ms total).
        // ----------------------------------------------------
        uint8_t trigger_pwr = 0x13;
        hal_i2c_write_reg(baro_addr, 0x1B, &trigger_pwr, 1);

        return true;
    }


    // ========================================================
    // BME280 / BMP280
    // ========================================================

    else if (detected_type == 2)
    {
        uint8_t raw[6];


        if (hal_i2c_read_reg(
                baro_addr,
                0xF7,
                raw,
                6) != 0)
        {
            return false;
        }


        // ----------------------------------------------------
        // Raw pressure
        // ----------------------------------------------------

        int32_t adc_P =
            (int32_t)(
                ((uint32_t)raw[0] << 12) |
                ((uint32_t)raw[1] << 4) |
                ((uint32_t)raw[2] >> 4)
            );


        // ----------------------------------------------------
        // Raw temperature
        // ----------------------------------------------------

        int32_t adc_T =
            (int32_t)(
                ((uint32_t)raw[3] << 12) |
                ((uint32_t)raw[4] << 4) |
                ((uint32_t)raw[5] >> 4)
            );


        // ====================================================
        // TEMPERATURE
        // ====================================================

        float v1 =
            (
                ((float)adc_T / 16384.0f) -
                ((float)bme_T1 / 1024.0f)
            ) *
            (float)bme_T2;


        float v2 =
            (
                ((float)adc_T / 131072.0f) -
                ((float)bme_T1 / 8192.0f)
            ) *
            (
                ((float)adc_T / 131072.0f) -
                ((float)bme_T1 / 8192.0f)
            ) *
            (float)bme_T3;


        bme_t_fine =
            (int32_t)(v1 + v2);


        data->temperature =
            (v1 + v2) /
            5120.0f;


        // ====================================================
        // PRESSURE
        // ====================================================

        float p1 =
            ((float)bme_t_fine / 2.0f) -
            64000.0f;


        float p2 =
            p1 *
            p1 *
            ((float)bme_P6) /
            32768.0f;


        p2 =
            p2 +
            p1 *
            ((float)bme_P5) *
            2.0f;


        p2 =
            (p2 / 4.0f) +
            ((float)bme_P4 *
             65536.0f);


        p1 =
            (
                ((float)bme_P3) *
                p1 *
                p1 /
                524288.0f
                +
                ((float)bme_P2) *
                p1
            ) /
            524288.0f;


        p1 =
            (
                1.0f +
                p1 / 32768.0f
            ) *
            ((float)bme_P1);


        if (p1 == 0.0f)
        {
            data->pressure =
                0.0f;
        }
        else
        {
            float p_val =
                1048576.0f -
                (float)adc_P;


            p_val =
                (
                    p_val -
                    (p2 / 4096.0f)
                ) *
                6250.0f /
                p1;


            float p1_calc =
                ((float)bme_P9) *
                p_val *
                p_val /
                2147483648.0f;


            float p2_calc =
                p_val *
                ((float)bme_P8) /
                32768.0f;


            data->pressure =
                p_val +
                (
                    p1_calc +
                    p2_calc +
                    (float)bme_P7
                ) /
                16.0f;
        }


        // ====================================================
        // ALTITUDE
        // ====================================================

        if (data->pressure > 0.0f &&
            p_reference > 0.0f)
        {
            data->altitude =
                44330.0f *
                (
                    1.0f -
                    powf(
                        data->pressure /
                        p_reference,
                        0.1902949f
                    )
                );
        }
        else
        {
            data->altitude =
                0.0f;
        }


        return true;
    }


    return false;
}


// ============================================================
// NON-BLOCKING BMP390 UPDATE
// ============================================================
//
// Returns:
//
// false = no new sample
// true  = new sample available
//
// ============================================================

bool bmp390_update(bmp390_data_t *data)
{
    if (data == NULL)
        return false;
    
    if (detected_type != 1)
        return false;


    switch (bmp390_state)
    {
        // ----------------------------------------------------
        // Start conversion
        // ----------------------------------------------------

        case BMP390_STATE_IDLE:

            if (!bmp390_start_measurement())
            {
                return false;
            }


            bmp390_state =
                BMP390_STATE_MEASURING;


            return false;


        // ----------------------------------------------------
        // Conversion in progress
        // ----------------------------------------------------

        case BMP390_STATE_MEASURING:

            /*
             * Not ready.
             *
             * Return immediately.
             */

            if (!bmp390_data_ready())
            {
                return false;
            }


            // ------------------------------------------------
            // Conversion complete
            // ------------------------------------------------

            if (!bmp390_read(data))
            {
                bmp390_state =
                    BMP390_STATE_IDLE;

                return false;
            }


            // ------------------------------------------------
            // Ready for next conversion
            // ------------------------------------------------

            bmp390_state =
                BMP390_STATE_IDLE;


            return true;
    }


    bmp390_state =
        BMP390_STATE_IDLE;


    return false;
}


// ============================================================
// REFERENCE PRESSURE
// ============================================================

void bmp390_set_reference_pressure(float p_ref)
{
    if (p_ref > 0.0f)
    {
        p_reference =
            p_ref;
    }
}