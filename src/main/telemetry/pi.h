/*
 * Configure serial port to parse pi-messages and provide facilities to send
 *
 * Copyright 2023 Till Blaha (Delft University of Technology)
 *
 * This file is part of Indiflight.
 *
 * Indiflight is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Indiflight is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.
 *
 * If not, see <https://www.gnu.org/licenses/>.
 */

/*
(C) tblaha 2023
 */

#pragma once

#include <string.h>
#include "common/maths.h"
#include "drivers/time.h"

extern float lastOffboardZ;

// Desired attitude commands
extern fp_quaternion_t eagle_att_sp;
extern float eagle_throttle_d;
extern float eagle_wx_d;
extern float eagle_wy_d;
extern float eagle_wz_d;
extern uint8_t offboard;

extern uint8_t eagle_active_pseudo;
extern timeUs_t eagle_pseudo_rx_us;
extern float eagle_spf_x;
extern float eagle_spf_y;
extern float eagle_spf_z;
extern float eagle_alpha_x;
extern float eagle_alpha_y;
extern float eagle_alpha_z;

extern uint8_t eagle_active_offboard;
extern uint8_t eagle_active_attitude;
extern uint8_t eagle_active_acro;

void initPiTelemetry(void);
void handlePiTelemetry(void);
void checkPiTelemetryState(void);

void freePiTelemetryPort(void);
void configurePiTelemetryPort(void);
