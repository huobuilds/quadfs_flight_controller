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
#include "filter.h"
#include "filter_def.h"

static const float sample_time_ms = TASK_INTERVAL_MS;
static filter_t fltr;

// Public members ========================================================

uint8_t filter_init(void)
{
    fltr.imu_data = sensor_update().imu_data;
    return iekf_init(fltr.imu_data);
}

filter_t filter_update(void)
{
    fltr.imu_data = sensor_update().imu_data;

    fltr.imu_f_data = iekf_orientation_estimation(sample_time_ms, fltr.imu_data);

    fltr.imu_f_data.roll -= IMU_ROLL_TILT_OFFSET;
    fltr.imu_f_data.pitch = -fltr.imu_f_data.pitch - IMU_PITCH_TILT_OFFSET;
    //yaw control is done  using yaw rate from gyro

    return fltr;
}