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
#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include "quadfs_def.h"
#include "filter.h"
#include "motor.h"
#include "setpoint.h"
#include "pid_controller.h"

typedef struct controller
{
    enum control_states ctrl_state;
    motor_t motor_data[MOTOR_NO];
    setpoint_t setpoint_data;
    sensor_t sensor_data;
    filter_t filter_data;
    pid_data_t pwm_out;
} controller_t;

uint8_t controller_init(void);
uint8_t controller_output_data(controller_t *output);

#endif // CONTROLLER_H