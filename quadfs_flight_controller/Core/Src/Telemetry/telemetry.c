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

#include <stdio.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "telemetry.h"
#include "telemetry_def.h"
#include "controller.h"
#include "quadfs_def.h"
#include "usbd_cdc_if.h"
#include "quadfs_msg.h"

static void print_startup_msg(void);

extern USBD_HandleTypeDef hUsbDeviceFS;

static controller_t tel;
TaskHandle_t telemetry_run_Handle = NULL;

static const tx_t output_ctrl[] = {
    {&tel.filter_data.imu_f_data.roll,  "roll"},
    {&tel.filter_data.imu_f_data.pitch, "pitch"},
    {&tel.filter_data.imu_f_data.yaw,   "yaw"},
    {&tel.filter_data.imu_data.gyroXn, "gyroXn"},
    {&tel.filter_data.imu_data.gyroYn, "gyroYn"},
    {&tel.filter_data.imu_data.accZn,  "accZn"},

    {&tel.pwm_data.pwm1, "pwm1"},
    {&tel.pwm_data.pwm2, "pwm2"},
    {&tel.pwm_data.pwm3, "pwm3"},
    {&tel.pwm_data.pwm4, "pwm4"},

    {&tel.filter_data.imu_data.accXn,  "accXn"},
    {&tel.filter_data.imu_data.accYn,  "accYn"},
    {&tel.filter_data.imu_data.gyroZn, "gyroZn"},
    {&tel.filter_data.imu_data.magXn,  "magXn"},
    {&tel.filter_data.imu_data.magYn,  "magYn"},
    {&tel.filter_data.imu_data.magZn,  "magZn"},
};

static const size_t output_ctrl_n =
    sizeof(output_ctrl) / sizeof(output_ctrl[0]);

static void telemetry_run(void *arg);
static void telemetry_update(const tx_t output[], size_t output_len);

// Public members ========================================================

uint8_t telemetry_init(void)
{
    if (telemetry_run_Handle != NULL) return 1U;

    return xTaskCreate(telemetry_run, "Telemetry Activity Task",
                       configMINIMAL_STACK_SIZE * 8,
                       NULL, TELEMETRY_PRIORITY, &telemetry_run_Handle) == pdPASS;
}

// Private members =======================================================

static void telemetry_run(void *arg)
{
    (void)arg;

    print_startup_msg();

    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (true)
    {
        if (ctrl_output_data(&tel))
           telemetry_update(output_ctrl, output_ctrl_n);

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10));
    }
}

static void telemetry_update(const tx_t output[], size_t output_len)
{
    static char msg[500];
    static bool header_sent = false;
    int pos = 0;

    USBD_CDC_HandleTypeDef *hcdc =
        (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

    if (output_len == 0 ||
        hcdc == NULL ||
        hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED ||
        hcdc->TxState != 0U) // Skip the row until USB is configured and or the previous transfer ends.
    {
        return;
    }

    for (size_t i = 0; i < output_len; i++)
    {
        int remaining = (int)sizeof(msg) - pos;
        int len;

        if (!header_sent){
             len = snprintf(msg + pos, remaining,
                           "%s,", output[i].id);
        }
        else{
            len = snprintf(msg + pos, remaining,
                           "%.4f,",*output[i].data);
        } 

        if (len < 0 || len >= remaining) return;

        pos += len;
    }

    if (pos >= (int)sizeof(msg) - 1)
    {
        int len = snprintf(msg, sizeof(msg),"ERROR: Telemetry buffer full\r\n");
        CDC_Transmit_FS((uint8_t *)msg, (uint16_t)len);
        return;
    }

    msg[pos - 1] = '\r';
    msg[pos++] = '\n';
    msg[pos] = '\0';

    if (CDC_Transmit_FS((uint8_t *)msg, (uint16_t)pos) == USBD_OK)
        header_sent = true;
}

static void print_startup_msg(void)
{
    controller_t ctrl;

    // Initialization complete.
    quadfs_msg_code(MODULE_GENERAL, MSG_INFO, APP_INIT_COMPLETE);
    vTaskDelay(pdMS_TO_TICKS(10U));

    // Firmware version.
    quadfs_msg_send(MODULE_GENERAL, MSG_INFO,
                    (const uint8_t *)FIRMWARE_VERSION_STRING,
                    sizeof(FIRMWARE_VERSION_STRING) - 1U);
    vTaskDelay(pdMS_TO_TICKS(10U));

    // Wait for the first available controller snapshot.
    if (xQueuePeek(controller_telemetry_q, &ctrl,
                pdMS_TO_TICKS(100U)) != pdPASS)
        return;

    // Current PWM values.
    quadfs_msg_16(MODULE_CONTROL, PWM1_ID, (int32_t)ctrl.pwm_data.pwm1);
    vTaskDelay(pdMS_TO_TICKS(10U));

    quadfs_msg_16(MODULE_CONTROL, PWM2_ID, (int32_t)ctrl.pwm_data.pwm2);
    vTaskDelay(pdMS_TO_TICKS(10U));

    quadfs_msg_16(MODULE_CONTROL, PWM3_ID, (int32_t)ctrl.pwm_data.pwm3);
    vTaskDelay(pdMS_TO_TICKS(10U));

    quadfs_msg_16(MODULE_CONTROL, PWM4_ID, (int32_t)ctrl.pwm_data.pwm4);
    vTaskDelay(pdMS_TO_TICKS(10U));

    // Current orientation angles.
    quadfs_msg_16(MODULE_FILTER, ROLL_ID, (int32_t)(ctrl.filter_data.imu_f_data.roll * ANGLE_SCALE));
    vTaskDelay(pdMS_TO_TICKS(10U));

    quadfs_msg_16(MODULE_FILTER, PITCH_ID, (int32_t)(ctrl.filter_data.imu_f_data.pitch * ANGLE_SCALE));
    vTaskDelay(pdMS_TO_TICKS(10U));

    quadfs_msg_16(MODULE_FILTER, YAW_ID, (int32_t)(ctrl.filter_data.imu_f_data.yaw * ANGLE_SCALE));
    vTaskDelay(pdMS_TO_TICKS(10U));
}