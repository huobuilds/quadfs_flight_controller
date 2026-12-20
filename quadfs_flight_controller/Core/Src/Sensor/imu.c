/**
 ******************************************************************************
 *  QuadFS - quadcopter flight controller built from scratch on STM32
 *
 *  Copyright (C) 2026  Henry Odoemelem <huobuilds@gmail.com>
 *
 *  SPDX-License-Identifier: GPL-3.0-or-later
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <https://www.gnu.org/licenses/>.
 ******************************************************************************
 */

#include "imu.h"
#include "i2c.h"
#include "quadfs_def.h"
#include "stm32f4xx_hal.h"
#include "median_filter.h"

static imu_t imu_data;

float ASAX, ASAY, ASAZ;

float gx_offset = 0.0f;
float gy_offset = 0.0f;
float gz_offset = 0.0f;

uint16_t who_i_am_acc_gyro = 0;

static float roll_rate_buffer[5]  = {0.0f};
static float pitch_rate_buffer[5] = {0.0f};
static float yaw_rate_buffer[5]   = {0.0f};

static uint8_t rate_buf_idx = 0U;

// Private function declarations =========================================

static uint8_t init_acc_gyro(void);
static uint8_t init_magnetometer(void);
static uint8_t gyro_calib(void);

static uint8_t read_accelerometer(void);
static uint8_t read_gyro(void);
static void read_magnetometer(void);

#if defined(USE_MAGNETOMETER)
static float convert_MAG_ASA_(int16_t ASA_);
#endif

// Public members ========================================================

uint8_t init_mpu(void)
{
    return init_acc_gyro() && init_magnetometer() && gyro_calib();
}

imu_t update_mpu_imu(void)
{
    read_accelerometer();
    read_gyro();
    read_magnetometer();

    return imu_data;
}

// Private members =======================================================

static uint8_t init_acc_gyro(void)
{
    uint8_t retry = 0;
    uint8_t read_buffer[1];

    who_i_am_acc_gyro = 0;

    while ((who_i_am_acc_gyro != WHO_AM_I_VAL_9250) &&
           (who_i_am_acc_gyro != WHO_AM_I_VAL_6050) &&
           (who_i_am_acc_gyro != WHO_AM_I_VAL_6500))
    {
        if (retry++ >= MAX_INIT_RETRIES) return 0U;

        if (i2c1_read(ADDRESS_AD0_LOW, WHO_AM_I, 1, read_buffer))
            who_i_am_acc_gyro = read_buffer[0];

        HAL_Delay(10);
    }

    // Configure accelerometer and gyroscope.

    return config_12c1_node(ADDRESS_AD0_LOW, ACCEL_CONFIG, ACCEL_4g, 1) &&
           config_12c1_node(ADDRESS_AD0_LOW, GYRO_CONFIG, GYRO_500dps, 1) &&
           config_12c1_node(ADDRESS_AD0_LOW, CONFIG, CUTOFF_94HZ, 1) &&
           config_12c1_node(ADDRESS_AD0_LOW, PWR_MGMT_1, RUN_MODE, 1) &&
           config_12c1_node(ADDRESS_AD0_LOW, SMPLRT_DIV, UPDATE_1KHZ, 1);
}

static uint8_t init_magnetometer(void)
{
#if defined(USE_MAGNETOMETER)

    // MPU6050 and MPU6500 do not have an internal magnetometer.

    if ((who_i_am_acc_gyro == WHO_AM_I_VAL_6050) ||
        (who_i_am_acc_gyro == WHO_AM_I_VAL_6500)) return 1U;

    int16_t ASAXD, ASAYD, ASAZD;

    // Enable bypass to configure the magnetometer.

    if (!config_12c1_node(ADDRESS_AD0_LOW, BYPASS_REG, BYPASS_EN, 1)) return 0U;

    int who_i_am = 0;
    uint8_t retry = 0;

    do
    {
        uint8_t read_buffer[1];

        if (retry++ >= MAX_INIT_RETRIES) return 0U;

        if (i2c1_read(AK8963_ADDRESS, WHO_AM_I_MAG, 1, read_buffer))
            who_i_am = read_buffer[0];

        HAL_Delay(10);

    } while (who_i_am != WHO_AM_I_VAL_MAG);

    // Power down magnetometer.

    if (!config_12c1_node(AK8963_ADDRESS, MAG_CNTL, MAG_PWR_DOWN, 1)) return 0U;

    HAL_Delay(1);

    // Enter Fuse ROM access mode.

    if (!config_12c1_node(AK8963_ADDRESS, MAG_CNTL, ROM_ACCESS_MODE, 1)) return 0U;

    HAL_Delay(1);

    uint8_t read_buffer[3];

    if (!i2c1_read(AK8963_ADDRESS, MAG_ASAX, 3, read_buffer)) return 0U;

    ASAXD = read_buffer[0];
    ASAYD = read_buffer[1];
    ASAZD = read_buffer[2];

    // Sensitivity adjustment.

    ASAX = convert_MAG_ASA_(ASAXD);
    ASAY = convert_MAG_ASA_(ASAYD);
    ASAZ = convert_MAG_ASA_(ASAZD);

    if (!config_12c1_node(AK8963_ADDRESS, MAG_CNTL, MAG_PWR_DOWN, 1)) return 0U;

    HAL_Delay(1);

    // Set 16-bit resolution and continuous measurement mode 2.

    return config_12c1_node(AK8963_ADDRESS, MAG_CNTL, MAG_RES, 1);

#else

    return 1U;

#endif
}

#if defined(USE_MAGNETOMETER)

static float convert_MAG_ASA_(int16_t ASA_)
{
    return ((((ASA_ - 128) * 0.5f) / 128.0f) + 1.0f);
}

#endif

static uint8_t gyro_calib(void)
{
    // Keep the drone stationary during calibration.

    int counter = 0;
    int counter_limit = 2000;

    int16_t gyroXD, gyroYD, gyroZD;
    uint8_t read_buffer[6];

    gx_offset = 0.0f;
    gy_offset = 0.0f;
    gz_offset = 0.0f;

    uint32_t start_time = HAL_GetTick();

    while (counter < counter_limit)
    {
        if ((HAL_GetTick() - start_time) >= GYRO_CALIB_TIMEOUT_MS) return 0U;

        if (i2c1_read(ADDRESS_AD0_LOW, GYRO_XOUT_H, 6, read_buffer))
        {
            gyroXD = read_buffer[0] << 8 | read_buffer[1];
            gyroYD = read_buffer[2] << 8 | read_buffer[3];
            gyroZD = read_buffer[4] << 8 | read_buffer[5];

            gx_offset += gyroXD;
            gy_offset += gyroYD;
            gz_offset += gyroZD;

            counter++;
        }

        HAL_Delay(2);
    }

    gx_offset = gx_offset / counter_limit;
    gy_offset = gy_offset / counter_limit;
    gz_offset = gz_offset / counter_limit;

    return 1U;
}

static uint8_t read_accelerometer(void)
{
    int16_t accXD, accYD, accZD;

    float sensitivity_4g = 8192.0f;

    uint8_t read_buffer[6];

    if (i2c1_read(ADDRESS_AD0_LOW, ACCEL_XOUT_H, 6, read_buffer))
    {
        accXD = read_buffer[0] << 8 | read_buffer[1];
        accYD = read_buffer[2] << 8 | read_buffer[3];
        accZD = read_buffer[4] << 8 | read_buffer[5];

        float accXn = (float)(accXD / sensitivity_4g);
        float accYn = (float)(accYD / sensitivity_4g);
        float accZn = (float)(accZD / sensitivity_4g);

        /*
         * Board convention: x forward, y left, z up.
         * Roll + = right side down.
         * Pitch + = nose up.
         * At rest: accZn = +1.
         */

        imu_data.accXn = (accXn - ACC_X_OFFSET_G) * ACC_X_SCALE_G;
        imu_data.accYn = (accYn - ACC_Y_OFFSET_G) * ACC_Y_SCALE_G;
        imu_data.accZn = (accZn - ACC_Z_OFFSET_G) * ACC_Z_SCALE_G;

        return 1U;
    }

    return 0U;
}

static uint8_t read_gyro(void)
{
    int16_t gyroXD, gyroYD, gyroZD;

    float sensitivity_500dps = 65.5f;

    uint8_t read_buffer[6];

    if (i2c1_read(ADDRESS_AD0_LOW, GYRO_XOUT_H, 6, read_buffer))
    {
        gyroXD = read_buffer[0] << 8 | read_buffer[1];
        gyroYD = read_buffer[2] << 8 | read_buffer[3];
        gyroZD = read_buffer[4] << 8 | read_buffer[5];

        /*
         * Board convention: x forward, y left, z up.
         * Roll + = right side down.
         * Pitch + = nose up.
         */

        // Convert to degrees per second.

        imu_data.gyroXn = (float)(gyroXD - gx_offset) / sensitivity_500dps;
        imu_data.gyroYn = (float)(gyroYD - gy_offset) / sensitivity_500dps;
        imu_data.gyroZn = (float)(gyroZD - gz_offset) / sensitivity_500dps;

        // Store measurements for median filtering.

        roll_rate_buffer[rate_buf_idx]  = imu_data.gyroXn;
        pitch_rate_buffer[rate_buf_idx] = imu_data.gyroYn;
        yaw_rate_buffer[rate_buf_idx]   = imu_data.gyroZn;

        rate_buf_idx = (rate_buf_idx + 1U) % 5U;

        imu_data.gyroXnf =  median_filter(roll_rate_buffer);
        imu_data.gyroYnf = -median_filter(pitch_rate_buffer); // sign flipped for pid use
        imu_data.gyroZnf = -median_filter(yaw_rate_buffer); // sign flipped for pid use

        // Pitch and yaw signs flipped for PID use.

        return 1U;
    }

    return 0U;
}

static void read_magnetometer(void)
{
#if defined(USE_MAGNETOMETER)

    if ((who_i_am_acc_gyro == WHO_AM_I_VAL_6050) ||
        (who_i_am_acc_gyro == WHO_AM_I_VAL_6500))
    {
        // No magnetometer: simulated values for the existing EKF.

        imu_data.magXn = 18.5f;
        imu_data.magYn = 2.0f;
        imu_data.magZn = 44.0f;

        return;
    }

    int16_t magXD, magYD, magZD;
    float magxr, magyr, magzr;

    uint8_t read_buffer[7];

    if (!i2c1_read(AK8963_ADDRESS, MAG_ST1, 1, read_buffer)) return;

    uint8_t st1 = read_buffer[0];

    // Check whether magnetometer data is ready.

    if (st1 & 0x01)
    {
        if (!i2c1_read(AK8963_ADDRESS, MAG_XOUT_L, 7, read_buffer)) return;

        magXD = read_buffer[0] | read_buffer[1] << 8;
        magYD = read_buffer[2] | read_buffer[3] << 8;
        magZD = read_buffer[4] | read_buffer[5] << 8;

        uint8_t st2 = read_buffer[6];

        // Check for magnetic sensor overflow.

        if (!(st2 & 0x08))
        {
            // Raw measurements.

            magxr = magXD * 0.15f * ASAX;
            magyr = magYD * 0.15f * ASAY;
            magzr = magZD * 0.15f * ASAZ;

            // Calibrated measurements.

            imu_data.magXn = magxr - 2.9423f;
            imu_data.magYn = -1.0f * (magyr - 33.2415f);
            imu_data.magZn = -1.0f * (magzr + 59.7366f);
        }
    }

#else

    // No magnetometer: simulated values for the existing EKF.

    imu_data.magXn = 18.5f;
    imu_data.magYn = 2.0f;
    imu_data.magZn = 44.0f;

#endif
}