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
#include "pid_controller.h"
#include "radio.h"
#include <stdbool.h>

static controller_t ctrl;
static const uint8_t tick_time = TASK_INTERVAL_MS; // 3 ms, approximately 333 Hz.

QueueHandle_t controller_telemetry_q = NULL;
TaskHandle_t controller_run_Handle = NULL;

static void controller_run(void *arg);
static void controller_update(void);
static void controller_reset(float yaw);

// Public members ========================================================

uint8_t controller_init(void)
{
    if (controller_run_Handle != NULL)
        return 1U;//alread initialized

    ctrl.pwm_data = turn_motors_off();
    ctrl.ctrl_state = controller_disabled;

    controller_reset(0.0f);

    if (controller_telemetry_q == NULL)
        controller_telemetry_q = xQueueCreate(1, sizeof(controller_t));

    if (controller_telemetry_q == NULL)
        return 0U;//queue cannot should not be null after creation

    return xTaskCreate(controller_run, "Controller Activity Task",
                       configMINIMAL_STACK_SIZE * 8,
                       NULL, CONTROLLER_PRIORITY,
                       &controller_run_Handle) == pdPASS;
}

uint8_t ctrl_output_data(controller_t *output)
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
        ctrl.filter_data = filter_update();

        controller_update();

        // Publish controller data for telemetry and status monitoring.
        xQueueOverwrite(controller_telemetry_q, &ctrl);

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(tick_time));
    }
}

static void controller_reset(float yaw)
{
    init_setpoints(yaw);
    init_pid_attitude_heading_controller(tick_time * 0.001f);
}

static void controller_update(void)
{
    const bool arm_on = channels[CH_SWA] > 1500U;
    const bool throttle_low = channels[CH_THR] <= 1100U;

    switch (ctrl.ctrl_state)
    {
        case controller_disabled:
            ctrl.pwm_data = turn_motors_off();
            if (!arm_on && throttle_low) ctrl.ctrl_state = start_stage;
            break;

        case start_stage:
            ctrl.pwm_data = turn_motors_off();

            if (!throttle_low){
                ctrl.ctrl_state = controller_disabled;
            }
            else if (arm_on)
            {
                controller_reset(ctrl.filter_data.imu_f_data.yaw);
                ctrl.ctrl_state = controller_enabled;
            }

            break;

        case controller_enabled:
            if (!arm_on)
            {
                ctrl.pwm_data = turn_motors_off();
                ctrl.ctrl_state = controller_disabled;
                break;
            }

            ctrl.setpoint_data = update_setpoints(ctrl.filter_data.imu_data.gyroZnf,
                                                    ctrl.filter_data.imu_f_data.yaw,
                                                    tick_time);

            ctrl.pwm_data = pid_attitude_heading_controller(ctrl.filter_data.imu_data,
                                                            ctrl.setpoint_data,
                                                            ctrl.filter_data);

            set_motors_pwm(ctrl.pwm_data);
            break;

        default:
            ctrl.pwm_data = turn_motors_off();
            ctrl.ctrl_state = controller_disabled;
            break;
    }
}