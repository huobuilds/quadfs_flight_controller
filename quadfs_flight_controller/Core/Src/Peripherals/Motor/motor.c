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
#include "motor.h"
#include <stdio.h>
#include "quadfs_def.h"
#include "main.h"

static uint16_t clamp_pwm_values(uint16_t value);
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
static motor_t motor[MOTOR_NO];

void motor_init(void)
{
    /*
     * Motor outputs:
     * PA0 -> TIM2_CH1
     * PA1 -> TIM2_CH2
     * PA8 -> TIM1_CH1
     * PA9 -> TIM1_CH2
     */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

    /*
     * TIM1 is an advanced timer.
     * This ensures the main output is enabled.
     */
    __HAL_TIM_MOE_ENABLE(&htim1);

    motor_turn_motors_off();
}

static uint16_t clamp_pwm_values(uint16_t value)
{
    if (value < PWM_MIN)
    {
        return PWM_MIN;
    }

    if (value > PWM_MAX)
    {
        return PWM_MAX;
    }

    return value;
}

void motor_set_motors_pwm(uint16_t pwm1, uint16_t pwm2,uint16_t pwm3,uint16_t pwm4)
{
    motor[0].pwm = clamp_pwm_values(pwm1);
    motor[1].pwm = clamp_pwm_values(pwm2);
    motor[2].pwm = clamp_pwm_values(pwm3);
    motor[3].pwm = clamp_pwm_values(pwm4);

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, motor[0].pwm); /* PA1 Motor 1 */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, motor[1].pwm); /* PA0 Motor 2 */

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, motor[2].pwm); /* PA9 Motor 3 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, motor[3].pwm); /* PA8 Motor 4 */
}

void motor_turn_motors_off(void)
{
    motor_set_motors_pwm(2000,2000,2000,2000);
}


uint16_t motor_radio_to_pwm(uint16_t radio_val)
{
    if (radio_val < RADIO_MIN) radio_val = RADIO_MIN;
    if (radio_val > RADIO_MAX) radio_val = RADIO_MAX;

    return PWM_MIN +
           ((uint32_t)(radio_val - RADIO_MIN) * (PWM_MAX - PWM_MIN)) /
           (RADIO_MAX - RADIO_MIN);
}

void motor_esc_calibrate_all(void)
{
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

    /*
        * TIM1 is an advanced timer.
        * This ensures the main output is enabled.
        */
    __HAL_TIM_MOE_ENABLE(&htim1);

    // 1. Send maximum throttle before powering ESCs
    motor_set_motors_pwm(4000,4000,4000,4000);

    HAL_Delay(5000);

    // LED ON
    HAL_GPIO_WritePin(status_led_GPIO_Port, GPIO_PIN_5, GPIO_PIN_SET);



    // Now connect/power the ESC battery here
    // Wait for ESC calibration beep
    HAL_Delay(5000);

    // 2. Send minimum throttle
    motor_set_motors_pwm(2000,2000,2000,2000);

    // Wait for confirmation beeps
    HAL_Delay(5000);
    // LED OFF
    HAL_GPIO_WritePin(status_led_GPIO_Port, GPIO_PIN_5, GPIO_PIN_RESET);
}

uint8_t motor_get_data(uint8_t index, motor_t *output)
{
    if (index >= MOTOR_NO || output == NULL)
    {
        return 0U;
    }

    *output = motor[index];

    return 1U;
}