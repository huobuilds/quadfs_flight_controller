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
#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>

typedef struct motor
{
    uint16_t pwm;
} motor_t;

void motor_init(void);
void motor_set_motors_pwm(uint16_t pwm1, uint16_t pwm2,uint16_t pwm3, uint16_t pwm4);
void motor_turn_motors_off(void);
uint16_t motor_radio_to_pwm(uint16_t radio_val);
void motor_esc_calibrate_all(void);
uint8_t motor_get_data(uint8_t index, motor_t *output);
#endif