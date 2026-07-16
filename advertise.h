/***************************************************************************//**
 * @file
 * @brief Thunderboard advertising header
 *******************************************************************************
 * # License
 * <b>Copyright 2020 Silicon Laboratories Inc. www.silabs.com</b>
 *******************************************************************************
 *
 * SPDX-License-Identifier: Zlib
 *
 * The licensor of this software is Silicon Laboratories Inc.
 *
 * This software is provided 'as-is', without any express or implied
 * warranty. In no event will the authors be held liable for any damages
 * arising from the use of this software.
 *
 * Permission is granted to anyone to use this software for any purpose,
 * including commercial applications, and to alter it and redistribute it
 * freely, subject to the following restrictions:
 *
 * 1. The origin of this software must not be misrepresented; you must not
 *    claim that you wrote the original software. If you use this software
 *    in a product, an acknowledgment in the product documentation would be
 *    appreciated but is not required.
 * 2. Altered source versions must be plainly marked as such, and must not be
 *    misrepresented as being the original software.
 * 3. This notice may not be removed or altered from any source distribution.
 *
 ******************************************************************************/

#ifndef ADVERTISE_H
#define ADVERTISE_H

#include <stdint.h>

void advertise_init(uint32_t unique_id);
void advertise_start(void);
void advertise_stop(void);

/***************************************************************************//**
 * Update the door sensor advertisement payload (primary advertising data).
 * Buffer update only — no radio activity of its own.
 *
 * @param door_state 0=closed, 1=open, 2=tamper, 0xFF=sensor fault
 * @param battery_percent 0-100, 0xFF=unknown
 * @param sequence Incremented by the caller on every payload update
 * @param field_strength Magnetic field in 0.1 mT units (placement tuning aid)
 ******************************************************************************/
void advertise_set_doorsensor_data(uint8_t door_state,
                                   uint8_t battery_percent,
                                   uint16_t sequence,
                                   int16_t field_strength);

/***************************************************************************//**
 * Change the advertising interval. No-op if the interval is unchanged;
 * otherwise restarts the advertiser with the new timing (if it is running).
 ******************************************************************************/
void advertise_set_interval_ms(uint32_t interval_ms);

#endif // ADVERTISE_H
