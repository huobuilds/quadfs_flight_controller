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

#include "quadfs_msg.h"
#include "usbd_cdc_if.h"
#include <string.h>
#include "quadfs_def.h"

/*
 * QuadFS Binary Messaging Protocol
 * All multi-byte numerical values use little-endian byte order.
 *
 * | Drone ID | Module ID | Payload Len | Msg Type | Payload | Checksum |
 * |  1 byte  |  1 byte   |   1 byte    |  1 byte  | N bytes | 2 bytes  |
 * |<---------------- Header (4) ---------------->|         |          |
 *
 * Byte 0      : Drone ID
 * Byte 1      : Module ID
 * Byte 2      : Payload length (0 - 255)
 * Byte 3      : Message type (Info, Warning, Error)
 * Byte 4...N+3: Payload
 * Byte N+4    : Checksum LSB
 * Byte N+5    : Checksum MSB
 *
 * Numerical payload:
 * | Data ID | Value LSB | Value MSB |
 * |  1 byte |  1 byte   |  1 byte   |
 *
 * Checksum: Sum of all header and payload bytes.
 *
 * Maximum packet size: Header (4) + Payload (255) + Checksum (2)
 *                    = 261 bytes.
 */
static uint8_t tx_buf[261];

extern USBD_HandleTypeDef hUsbDeviceFS;

uint8_t quadfs_msg_send(module_id_t module, msg_type_t type,
                        const uint8_t *payload, uint8_t len)
{
    USBD_CDC_HandleTypeDef *hcdc =
        (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

    // Check USB availability before modifying the buffer.
    if (hcdc == NULL ||
        hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED ||
        hcdc->TxState != 0U)
    {
        return 0U;
    }

    if (payload == NULL && len > 0U)
        return 0U;

    // Header
    tx_buf[0] = DRONE_ID;
    tx_buf[1] = (uint8_t)module;
    tx_buf[2] = len;
    tx_buf[3] = (uint8_t)type;

    // Payload
    if (len > 0U)
        memcpy(&tx_buf[4], payload, len);

    uint16_t pos = 4U + len;

    // Calculate checksum.
    uint16_t checksum = 0U;

    for (uint16_t i = 0; i < pos; i++)
        checksum += tx_buf[i];

    // Append checksum in little-endian format.
    tx_buf[pos++] = (uint8_t)(checksum & 0xFFU);
    tx_buf[pos++] = (uint8_t)(checksum >> 8);

    // Transmit complete packet.
    return CDC_Transmit_FS(tx_buf, pos) == USBD_OK;
}

uint8_t quadfs_msg_code(module_id_t module, msg_type_t type,
                        uint8_t code)
{
    return quadfs_msg_send(module, type, &code, 1U);
}

uint8_t quadfs_msg_16(module_id_t module, uint8_t data_id,
                      int32_t value)
{
    //accept 16bit signed and unsigned range
    if (value < INT16_MIN || value > (int32_t)UINT16_MAX)
        return 0U;

    uint16_t raw = (uint16_t)value;
    uint8_t payload[3];

    payload[0] = data_id;
    payload[1] = (uint8_t)(raw & 0xFFU);
    payload[2] = (uint8_t)(raw >> 8);

    return quadfs_msg_send(module, MSG_INFO, payload, sizeof(payload));
}