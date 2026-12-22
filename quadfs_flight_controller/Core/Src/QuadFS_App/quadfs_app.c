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

#include <stdint.h>
#include "quadfs_app.h"
#include "quadfs_def.h"
#include "quadfs_msg.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usb_device.h"
#include "motor.h"
#include "radio.h"
#include "sensor.h"
#include "filter.h"
#include "controller.h"
#include "telemetry.h"
#include "status_monitor.h"

typedef enum
{
    APP_INIT_HARDWARE,
    APP_INIT_SENSOR,
    APP_INIT_FILTER,
    APP_INIT_CONTROLLER,
    APP_INIT_TELEMETRY,
    APP_INIT_STATUS_MONITOR,
    APP_START_SCHEDULER,
    APP_FAULT

} app_init_state_t;

static void peripherals_init(void);
static void dwt_delay_ms(uint32_t ms);
// Public members =======================================================

void init_hardware(void)
{
    app_init_state_t state = APP_INIT_HARDWARE;
    uint8_t motor_initialized = 0U;

    while (1)
    {
        switch (state)
        {
            case APP_INIT_HARDWARE:
                peripherals_init();
                motor_initialized = 1U;
                state = APP_INIT_SENSOR;
                break;

            case APP_INIT_SENSOR:
                if (sensor_init()){
                    state = APP_INIT_FILTER;
                }
                else{
                    quadfs_msg_code(MODULE_SENSOR, MSG_ERROR, SENSOR_INIT_FAILED);
                    state = APP_FAULT;
                }
                break;

            case APP_INIT_FILTER:
                if (filter_init()){
                    state = APP_INIT_CONTROLLER;
                }
                else{
                    quadfs_msg_code(MODULE_FILTER, MSG_ERROR, FILTER_INIT_FAILED);
                    state = APP_FAULT;
                }
                break;

            case APP_INIT_CONTROLLER: // freeRTOS Task 1
                if (controller_init()){
                    state = APP_INIT_TELEMETRY;
                }
                else{
                    quadfs_msg_code(MODULE_CONTROL, MSG_ERROR, CONTROLLER_INIT_FAILED);
                    state = APP_FAULT;
                }
                break;

            case APP_INIT_TELEMETRY: // freeRTOS Task 2
                if (telemetry_init()){
                    state = APP_INIT_STATUS_MONITOR;
                }
                else{
                    quadfs_msg_code(MODULE_TELEMETRY, MSG_ERROR, TELEMETRY_INIT_FAILED);
                    state = APP_FAULT;
                }
                break;

            case APP_INIT_STATUS_MONITOR: // freeRTOS Task 3
                if (status_monitor_init()){
                    state = APP_START_SCHEDULER;
                }
                else{
                    quadfs_msg_code(MODULE_STATUS, MSG_ERROR, STATUS_INIT_FAILED);
                    state = APP_FAULT;
                }
                break;

            case APP_START_SCHEDULER:
                vTaskStartScheduler();

                // The scheduler should not return.
                quadfs_msg_code(MODULE_GENERAL, MSG_ERROR, SCHEDULER_START_FAILED);
                state = APP_FAULT;
                break;

            case APP_FAULT:
            default:
                if (motor_initialized)
                    motor_turn_motors_off();

                // Enable CPU cycle counter.
                CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
                DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

                // Fast LED blink: 10 Hz.
                while (1)
                {
                    HAL_GPIO_TogglePin(status_led_GPIO_Port, status_led_Pin);
                    // Use DWT instead of HAL_Delay(), because FreeRTOS may mask
                    // the TIM10 interrupt responsible for updating the HAL tick
                    // before the scheduler starts.
                    dwt_delay_ms(50U);
                }
        }
    }
}

// Private members ======================================================

static void peripherals_init(void)
{
    MX_USB_DEVICE_Init();
    motor_init();
    usart_radio_dma_start();
    HAL_Delay(200);
}

static void dwt_delay_ms(uint32_t ms)
{   // CPU cycle counter.
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (SystemCoreClock / 1000U) * ms;
    while ((DWT->CYCCNT - start) < cycles);
}
