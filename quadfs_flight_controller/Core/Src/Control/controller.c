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

#include "controller.h"
#include "task.h"
#include "queue.h"
#include "radio.h"
#include <stdbool.h>

static controller_t ctrl;
static const uint8_t tick_time = TASK_INTERVAL_MS; // 3 ms, approximately 333 Hz.

QueueHandle_t controller_telemetry_q = NULL;
TaskHandle_t controller_run_Handle = NULL;

static void controller_run(void *arg);
static void controller_update(void);
static void controller_reset(float yaw);
static void update_queue(void);
// Public members ========================================================

uint8_t controller_init(void)
{
    if (controller_run_Handle != NULL)
        return 1U;//already initialized

    motor_turn_motors_off();
    ctrl.ctrl_state = controller_disabled;

    controller_reset(0.0f);

    if (controller_telemetry_q == NULL)
        controller_telemetry_q = xQueueCreate(1, sizeof(controller_t));

    if (controller_telemetry_q == NULL)
        return 0U;//queue should not be null after creation

    return xTaskCreate(controller_run, "Controller Activity Task",
                       configMINIMAL_STACK_SIZE * 8,
                       NULL, CONTROLLER_PRIORITY,
                       &controller_run_Handle) == pdPASS;
}

uint8_t controller_output_data(controller_t *output)
{
    if (output == NULL || controller_telemetry_q == NULL)
        return 0U;

    return xQueuePeek(controller_telemetry_q, output, 0) == pdPASS;
}

// Private members =======================================================

static void controller_run(void *arg)
{
    (void)arg;
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (true)
    {
        update_channels();
        ctrl.sensor_data = sensor_update();
        ctrl.filter_data = filter_update(ctrl.sensor_data);
        ctrl.setpoint_data = setpoints_update(ctrl.filter_data.yaw, tick_time);
        controller_update();
        update_queue();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(tick_time));
    }
}

static void update_queue(void)
{
    uint8_t i;
    for (i = 0; i < MOTOR_NO; i++)
    {
        motor_get_data(i, &ctrl.motor_data[i]);
    }
    // Publish controller data for telemetry and status monitoring.
    xQueueOverwrite(controller_telemetry_q, &ctrl);
}

static void controller_reset(float yaw)
{
    setpoints_init(yaw);
    pid_attitude_heading_controller_init(tick_time * 0.001f);
}

static void controller_update(void)
{
    const bool arm_on = channels[CH_SWA] > 1500U;
    const bool throttle_low = channels[CH_THR] <= 1100U;

    switch (ctrl.ctrl_state)
    {
        case controller_disabled:
            motor_turn_motors_off();
            if (!arm_on && throttle_low) ctrl.ctrl_state = start_stage;
            break;

        case start_stage:
            motor_turn_motors_off();

            if (!throttle_low){
                ctrl.ctrl_state = controller_disabled;
            }
            else if (arm_on)
            {
                controller_reset(ctrl.filter_data.yaw);
                ctrl.ctrl_state = controller_enabled;
            }

            break;

        case controller_enabled:
            if (!arm_on)
            {
                motor_turn_motors_off();
                ctrl.ctrl_state = controller_disabled;
                break;
            }
            
            ctrl.pwm_out = pid_attitude_heading_controller_update(ctrl.sensor_data.imu_data,ctrl.setpoint_data,ctrl.filter_data);
            motor_set_motors_pwm(ctrl.pwm_out.pwm1,ctrl.pwm_out.pwm2,ctrl.pwm_out.pwm3,ctrl.pwm_out.pwm4);
            break;

        default:
            motor_turn_motors_off();
            ctrl.ctrl_state = controller_disabled;
            break;
    }
}