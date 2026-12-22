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

#include "radio.h"
#include "setpoint.h"
#include "quadfs_def.h"
#include <stdlib.h>

#define CH_MAX                  2000
#define CH_MID                  1500
#define CH_MIN                  1000

// Roll stick does not cover the full PWM range.
#define CH_ROL_MIN              1043
#define CH_ROL_MAX              1970

#define THR_LOW                 1100u
#define YAW_RATE_DEG_PER_SEC    200.0f

#if defined(USE_MAGNETOMETER)

#define CW_LIMIT                1525u
#define CCW_LIMIT               1450u

static float RC_delta_yaw = 0.0f;
static float prev_yaw_z   = 0.0f;

#else

#define YAW_DEADBAND_US         30u

#endif

static setpoint_t setpoint_data;

static float map_ch_ref(float ref_max, float ref_min, float ch_max, float ch_min, float ch_val);

static float calc_attitude_setpoint(uint16_t ch);

#if defined(USE_MAGNETOMETER)

static float wrap_180(float angle);
static float calc_heading_setpoint(double yaw_z, uint8_t tick_time);

#else

static float constrain_float(float x, float min_val, float max_val);
static float get_rc_yaw_normalized(uint16_t yaw_ch);
static float yaw_rate_setpoint_no_mag(void);

#endif

void setpoints_init(double yaw_z)
{
#if defined(USE_MAGNETOMETER)

    RC_delta_yaw = 0.0f;
    prev_yaw_z = yaw_z;
    setpoint_data.yaw_ref = yaw_z;

#else

    (void)yaw_z;
    setpoint_data.yaw_ref = 0.0f;

#endif
}


static float map_ch_ref(float ref_max, float ref_min,
                        float ch_max, float ch_min,
                        float ch_val)
{
    return ref_min + ((ch_val - ch_min) * (ref_max - ref_min)) / (ch_max - ch_min);
}


static float calc_attitude_setpoint(uint16_t ch)
{
    const uint8_t margin = 30;
    const float ref_max = 15.0f;
    const float ref_min = 0.0f;

    float ch_val = (float)channels[ch];
    float UP_LIMIT = CH_MID + margin;
    float DOWN_LIMIT = CH_MID - margin;

    if (ch_val >= UP_LIMIT)
    {
        return (ch == CH_PIT) ?  -map_ch_ref(ref_max, ref_min,CH_MAX, UP_LIMIT, ch_val) : 
                                    map_ch_ref(ref_max, ref_min, CH_ROL_MAX, UP_LIMIT, ch_val);
    }

    if (ch_val <= DOWN_LIMIT)
    {
        return (ch == CH_PIT) ? -map_ch_ref(ref_min, -ref_max, DOWN_LIMIT, CH_MIN, ch_val) :
                                    map_ch_ref(ref_min, -ref_max, DOWN_LIMIT, CH_ROL_MIN, ch_val);
    }

    // Stick within deadband.
    return 0.0f;
}


#if defined(USE_MAGNETOMETER)

// Wrap angle to [-180, 180) degrees.
static float wrap_180(float angle)
{
    // Add 180° and use fmodf() to remove full 360° rotations.
    angle = fmodf(angle + 180.0f, 360.0f);

    // fmodf() can return a negative remainder, add 360° to normalize it.
    if (angle < 0.0f)
    {
        angle += 360.0f;
    }

    // Convert from [0, 360) to [-180, 180) by subtracting 180°.
    return angle - 180.0f;
}


// Returns the desired yaw angle in degrees.
static float calc_heading_setpoint(double yaw_z,
                                   uint8_t tick_time)
{
    uint16_t throttle_ch = channels[CH_THR];
    uint16_t yaw_ch = channels[CH_YAW];

    float dt = tick_time * 0.001f;
    float yaw_increment = YAW_RATE_DEG_PER_SEC * dt;

    // Accumulate pilot yaw command above the throttle threshold.
    if (throttle_ch > THR_LOW)
    {
        if (yaw_ch > CW_LIMIT)
        {
            RC_delta_yaw += yaw_increment;
        }

        if (yaw_ch < CCW_LIMIT)
        {
            RC_delta_yaw -= yaw_increment;
        }
    }

    // RC_delta_yaw: accumulated commanded rotation.
    // (yaw_z - prev_yaw_z): actual rotation since the previous loop.
    // Subtract actual rotation to obtain the remaining commanded rotation.
    RC_delta_yaw -= (yaw_z - prev_yaw_z);
    prev_yaw_z = yaw_z;

    // Compute and wrap the desired heading.
    return wrap_180(RC_delta_yaw + yaw_z);
}


#else


static float constrain_float(float x, float min_val, float max_val)
{
    if (x > max_val)
    {
        return max_val;
    }

    if (x < min_val)
    {
        return min_val;
    }

    return x;
}


// Normalize yaw stick input to [-1.0, 1.0].
static float get_rc_yaw_normalized(uint16_t yaw_ch)
{
    int32_t yaw_error_us = (int32_t)yaw_ch - CH_MID; // microseconds

    // Apply deadband around the stick center.
    if (abs(yaw_error_us) <= YAW_DEADBAND_US)
    {
        return 0.0f;
    }

    float rc_yaw = (float)yaw_error_us / (CH_MAX - CH_MID);

    return constrain_float(rc_yaw, -1.0f, 1.0f);
}


// Returns the desired yaw rate in degrees per second.
static float yaw_rate_setpoint_no_mag(void)
{
    // Command zero yaw rate at low throttle.
    if (channels[CH_THR] <= THR_LOW)
    {
        return 0.0f;
    }

    return get_rc_yaw_normalized(channels[CH_YAW]) * YAW_RATE_DEG_PER_SEC;
}

#endif


setpoint_t setpoints_update(double yaw_z, uint8_t tick_time)
{
    setpoint_data.throttle_z = map_ch_ref(MAX_THROTTLE, MIN_THROTTLE, CH_MAX, CH_MIN, channels[CH_THR]);

    setpoint_data.roll_ref = calc_attitude_setpoint(CH_ROL);
    setpoint_data.pitch_ref = calc_attitude_setpoint(CH_PIT);

#if defined(USE_MAGNETOMETER)

    // Use heading hold.
    setpoint_data.yaw_ref = calc_heading_setpoint(yaw_z, tick_time);

#else

    // Use yaw rate control instead of heading hold.
    (void)yaw_z;
    (void)tick_time;

    setpoint_data.yaw_ref = yaw_rate_setpoint_no_mag();

#endif

    return setpoint_data;
}