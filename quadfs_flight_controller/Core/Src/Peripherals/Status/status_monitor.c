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

#include "status_monitor.h"
#include "controller.h"
#include "quadfs_def.h"
#include "main.h"
#include "task.h"

TaskHandle_t Status_indicator_Handle = NULL;

static const uint8_t tick_time = 20U; // 20 ms, 50 Hz update frequency.

static void status_monitor(void *arg);

// Public members ========================================================

uint8_t status_monitor_init(void)
{
    if (Status_indicator_Handle != NULL)
        return 1U;

    return xTaskCreate(status_monitor, "Status indicator Activity Task",
                       configMINIMAL_STACK_SIZE * 4,
                       NULL, MONITOR_PRIORITY, &Status_indicator_Handle) == pdPASS ? 1U : 0U;
}

// Private members =======================================================

static void status_monitor(void *arg)
{
    (void)arg;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint32_t last_toggle_time = HAL_GetTick();
    bool first_entry = true;
    controller_t ctrl_data;

    while (true)
    {
        uint32_t now = HAL_GetTick();

        if (ctrl_output_data(&ctrl_data) &&
            ctrl_data.ctrl_state == controller_enabled)
        {
            // Armed.
            if (first_entry)
            {
                HAL_GPIO_WritePin(status_led_GPIO_Port, status_led_Pin, GPIO_PIN_SET);
                first_entry = false;
            }

            last_toggle_time = now;
        }
        else
        {
            // Unarmed or no controller data available.
            first_entry = true;

            if ((now - last_toggle_time) >= 500U)
            {
                // ON 500 ms, OFF 500 ms: 1 Hz blink.
                HAL_GPIO_TogglePin(status_led_GPIO_Port, status_led_Pin);
                last_toggle_time = now;
            }
        }

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(tick_time));
    }
}