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

/* Includes ------------------------------------------------------------------*/
#include "pid_controller.h"
#include "math.h"
#include <stdbool.h>

typedef struct pid_controller
{
    float pos_z_integral;
    float roll_integral;
    float pitch_integral;
    float yaw_integral;

    float torque_control_limit;     //  attitude can only command +-0.60N of thrust
    float torque_control_limit_yaw; //  yaw can only command +-0.30N of thrust
    float pos_z_thrust_limit;

    bool is_pos_z_saturated;
    bool is_roll_saturated;
    bool is_pitch_saturated;
    bool is_yaw_saturated;

    bool is_pos_z_same_sign;
    bool is_roll_same_sign;
    bool is_pitch_same_sign;
    bool is_yaw_same_sign;

    // correction ie thrust or torque input required to correct errors
    float pos_z_correction;
    float roll_correction;
    float pitch_correction;
    float yaw_correction;
    float pos_z_torque_temp;
    float roll_torque_temp;
    float pitch_torque_temp;
    float yaw_torque_temp;

    float pos_z_derivative;
    float roll_derivative;
    float pitch_derivative;
    float yaw_derivative;

    float pos_z_error;
    float pos_z_prev_error;
    float roll_error;
    float pitch_error;
    float yaw_error;

    float dt;

    float min_thrust;
    float max_thrust;
    float pwm_max;
    float pwm_min;

    float F1;
    float F2;
    float F3;
    float F4;

    pid_data_t pwm;
} pid_controller_t;

static pid_controller_t pid;

static float moment_limit(float moment, float limit);
static bool check_sign(float moment, float error);
static bool check_saturation(float moment, float moment_temp);
static float calc_integral(bool is_saturated, bool is_same_sign, float error, float integral, float dt);
static void motor_mixing(const setpoint_t setpoint);
static void saturate_force(void);
static void force_to_pwm(void);
static float limit_force(float F);
static float calc_pwm(float F);
static void limit_correction();
static void monitor_saturation();
static void monitor_sign_change();
static void calc_control_input();
static void calc_derivative_part(const imu_t imu);
static void calc_integral_part();
static void calc_proportional_part(const setpoint_t setpoint, const filter_t actual,const imu_t imu);
static float wrap_180(float angle);

// Wrap any angle to ±180°
static float wrap_180(float angle)
{
    angle = fmodf(angle + 180.0f, 360.0f);
    if (angle < 0.0f) angle += 360.0f;
    return angle - 180.0f;
}

void pid_attitude_heading_controller_init(const float dt)
{
    pid.pos_z_integral = 0.0f;
    pid.roll_integral = 0.0f;
    pid.pitch_integral = 0.0f;
    pid.yaw_integral = 0.0f;

    pid.is_pos_z_saturated = false;
    pid.is_roll_saturated = false;
    pid.is_pitch_saturated = false;
    pid.is_yaw_saturated = false;

    pid.is_pos_z_same_sign = false;
    pid.is_roll_same_sign = false;
    pid.is_pitch_same_sign = false;
    pid.is_yaw_same_sign = false;

    pid.pos_z_prev_error = 0.0f;

    pid.torque_control_limit = ATTITUDE_MOMENT_LIMIT;
    pid.torque_control_limit_yaw = YAW_MOMENT_LIMIT;

    pid.pos_z_thrust_limit = MAX_THROTTLE;

    pid.dt = dt;

    pid.min_thrust = MIN_THRUST;
    pid.max_thrust = MAX_THRUST;
    pid.pwm_max = PWM_MAX;
    pid.pwm_min = PWM_MIN;

    pid.pwm.pwm1 = 2000;
    pid.pwm.pwm2 = 2000;
    pid.pwm.pwm3 = 2000;
    pid.pwm.pwm4 = 2000;
}

pid_data_t pid_attitude_heading_controller_update(const imu_t imu, const setpoint_t setpoint, const filter_t actual)
{
    // /*    //// PID controller  steps
    //      calc_proportional_part
    //      calc_integral_part
    //      calc_derivative_part
    //      calc_control_input
    //      limit_correction
    //      monitor_saturation
    //      monitor_sign_change
    //      motor_mixing
    //      saturate_force();
    //      force_to_pwm();
    //      return pwm;
    //  */


    calc_proportional_part(setpoint, actual,imu);
    calc_integral_part();
    calc_derivative_part(imu);
    calc_control_input();
    limit_correction();
    monitor_saturation();
    monitor_sign_change();
    motor_mixing(setpoint);
    saturate_force();
    force_to_pwm();

    return pid.pwm;
}


static void calc_proportional_part(const setpoint_t setpoint, const filter_t actual,const imu_t imu)
{
    static float to_rad = TO_RAD;
    
    // P
    pid.roll_error = (setpoint.roll_ref - actual.roll) * to_rad;
    pid.pitch_error = (setpoint.pitch_ref - actual.pitch) * to_rad;

    #if defined(USE_MAGNETOMETER)
        // Compute heading error — always take the shortest angular path
        float yaw_error = wrap_180(setpoint.yaw_ref - actual.yaw); // angle hold control
        pid.yaw_error = yaw_error * to_rad;
    #else
        float setpoint_yaw_rate =  setpoint.yaw_ref; // in this case the input(setpoint.yaw_ref) is the yaw rate (not angle yaw)
        float yaw_rate_error = setpoint_yaw_rate - imu.gyroZnf; //yaw rate control
        pid.yaw_error = yaw_rate_error * to_rad;
    #endif
}
static void calc_integral_part()
{
    pid.roll_integral = calc_integral(pid.is_roll_saturated, pid.is_roll_same_sign, pid.roll_error, pid.roll_integral, pid.dt);
    pid.pitch_integral = calc_integral(pid.is_pitch_saturated, pid.is_pitch_same_sign, pid.pitch_error, pid.pitch_integral, pid.dt);
    pid.yaw_integral = calc_integral(pid.is_yaw_saturated, pid.is_yaw_same_sign, pid.yaw_error, pid.yaw_integral, pid.dt);
}
static void calc_derivative_part(const imu_t imu)
{
    static float to_rad = TO_RAD;
    // D
    //  -gyro rate has less noise and no derivative kick and has same waveform as a derivative.
    pid.roll_derivative = (0.0f - imu.gyroXnf) * to_rad;
    pid.pitch_derivative = (0.0f - imu.gyroYnf) * to_rad;
    pid.yaw_derivative = (0.0f - imu.gyroZnf) * to_rad;
}

static void calc_control_input()
{
    // calc. Input torque to the system
    pid.roll_correction = p_roll_gain * pid.roll_error + i_roll_gain * pid.roll_integral + d_roll_gain * pid.roll_derivative;
    pid.pitch_correction = p_pitch_gain * pid.pitch_error + i_pitch_gain * pid.pitch_integral + d_pitch_gain * pid.pitch_derivative;
    pid.yaw_correction = p_yaw_gain * pid.yaw_error + i_yaw_gain * pid.yaw_integral + d_yaw_gain * pid.yaw_derivative;

    pid.roll_torque_temp = pid.roll_correction;
    pid.pitch_torque_temp = pid.pitch_correction;
    pid.yaw_torque_temp = pid.yaw_correction;
}
static void monitor_sign_change()
{
    // check signs
    pid.is_roll_same_sign = check_sign(pid.roll_correction, pid.roll_error);
    pid.is_pitch_same_sign = check_sign(pid.pitch_correction, pid.pitch_error);
    pid.is_yaw_same_sign = check_sign(pid.yaw_correction, pid.yaw_error);
    // end check signs
}
static void monitor_saturation()
{
    // check saturation
    pid.is_roll_saturated = check_saturation(pid.roll_correction, pid.roll_torque_temp);
    pid.is_pitch_saturated = check_saturation(pid.pitch_correction, pid.pitch_torque_temp);
    pid.is_yaw_saturated = check_saturation(pid.yaw_correction, pid.yaw_torque_temp);
    // end check saturation
}
static void limit_correction()
{
    // Do saturation
    pid.roll_correction = moment_limit(pid.roll_correction, pid.torque_control_limit);
    pid.pitch_correction = moment_limit(pid.pitch_correction, pid.torque_control_limit);
    pid.yaw_correction = moment_limit(pid.yaw_correction, pid.torque_control_limit_yaw);
    // end do saturation
}
static float calc_integral(bool is_saturated, bool is_same_sign, float error, float integral, float dt)
{
    //integral anti-windup clamping
    return (is_saturated && is_same_sign) ? integral : (integral + (error * dt));  
    //return  (integral + (error * dt)); // no clamping
}
static bool check_saturation(float moment, float moment_temp)
{
    return moment != moment_temp;
}
static bool check_sign(float moment, float error)
{
    return (moment * error) > 0.0f;
}
static float moment_limit(float moment, float limit)
{
    limit = fabsf(limit);
    if (fabsf(moment) > limit)
        moment = moment < 0.0f ? -1.0f*limit : limit;
    return moment;
}

static void motor_mixing(const setpoint_t setpoint)
{
    float throttle_force = setpoint.throttle_z;
    
    float pid_max = PID_LIMIT; // N allowed for roll,pitch and yaw pid
    float K_F_M = K_F / K_M;   

    if (throttle_force > (pid.max_thrust - pid_max)) 
        throttle_force = (pid.max_thrust - pid_max);


    // calc. control force for each motor
    pid.F1 = throttle_force - 0.25f * pid.roll_correction / arm_len_C45 + 0.25f * pid.pitch_correction / arm_len_C45 + 0.25f * pid.yaw_correction * K_F_M;
    pid.F2 = throttle_force - 0.25f * pid.roll_correction / arm_len_C45 - 0.25f * pid.pitch_correction / arm_len_C45 - 0.25f * pid.yaw_correction * K_F_M;
    pid.F3 = throttle_force + 0.25f * pid.roll_correction / arm_len_C45 - 0.25f * pid.pitch_correction / arm_len_C45 + 0.25f * pid.yaw_correction * K_F_M;
    pid.F4 = throttle_force + 0.25f * pid.roll_correction / arm_len_C45 + 0.25f * pid.pitch_correction / arm_len_C45 - 0.25f * pid.yaw_correction * K_F_M;
}
static void saturate_force()
{
    // Limit thrust
    pid.F1 = limit_force(pid.F1);
    pid.F2 = limit_force(pid.F2);
    pid.F3 = limit_force(pid.F3);
    pid.F4 = limit_force(pid.F4);
}
static void force_to_pwm()
{
    // Map forces to PWM values
    pid.pwm.pwm1 = calc_pwm(pid.F1); // M1
    pid.pwm.pwm2 = calc_pwm(pid.F2); // M2
    pid.pwm.pwm3 = calc_pwm(pid.F3); // M3
    pid.pwm.pwm4 = calc_pwm(pid.F4); // M4
}
static float limit_force(float F)
{
    F = (F < pid.min_thrust) ? pid.min_thrust : F;
    F = (F > pid.max_thrust) ? pid.max_thrust : F;
    return F;
}

static float calc_pwm(float F)
{
    return (int)((pid.pwm_min + ((F - pid.min_thrust) * (pid.pwm_max - pid.pwm_min)) / (pid.max_thrust - pid.min_thrust)));
}