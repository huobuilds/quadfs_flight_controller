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

#ifndef QUADFS_MSG_H
#define QUADFS_MSG_H

#include "quadfs_def.h"

uint8_t quadfs_msg_send(module_id_t module, msg_type_t type, const uint8_t *payload, uint8_t len);
uint8_t quadfs_msg_code(module_id_t module, msg_type_t type, uint8_t code);
uint8_t quadfs_msg_16(module_id_t module, uint8_t data_id, int32_t value);

#endif // QUADFS_MSG_H