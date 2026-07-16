/***************************************************************************//**
 * @file
 * @brief Thunderboard advertising
 *******************************************************************************
 * # License
 * <b>Copyright 2022 Silicon Laboratories Inc. www.silabs.com</b>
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

#include <stdio.h>
#include "sl_bluetooth.h"
#include "gatt_db.h"
#include "app_assert.h"
#include "sl_power_supply.h"
#include "board.h"
#include "advertise.h"

// -----------------------------------------------------------------------------
// Private macros

// -------------------------------
// Advertising flags (common)

#define ADVERTISE_FLAGS_LENGTH                      2
#define ADVERTISE_FLAGS_TYPE                        0x01

/** Bit mask for flags advertising data type. */
#define ADVERTISE_FLAGS_LE_LIMITED_DISCOVERABLE     0x01
#define ADVERTISE_FLAGS_LE_GENERAL_DISCOVERABLE     0x02
#define ADVERTISE_FLAGS_BR_EDR_NOT_SUPPORTED        0x04

// -------------------------------
// Scan Response

#define ADVERTISE_MANDATORY_DATA_LENGTH             5
#define ADVERTISE_MANDATORY_DATA_TYPE_MANUFACTURER  0xFF

#define ADVERTISE_COMPANY_ID                        0x0047 /* Silicon Labs */
#define ADVERTISE_FIRMWARE_ID                       0x0002

/** Complete local name. */
#define ADVERTISE_TYPE_LOCAL_NAME                   0x09
#define ADVERTISE_DEVICE_NAME_LEN_MAX               20
#define ADVERTISE_DEVICE_NAME_DEFAULT_PREFIX        "Thunderboard "
#define ADVERTISE_DEVICE_NAME_DEFAULT_SUFFIX        "#00000"
#define ADVERTISE_DEVICE_NAME_FORMAT_STRING         "#%05d"

// -------------------------------
// Door sensor frame (primary advertising data)

#define ADVERTISE_DOORSENSOR_COMPANY_ID          0xFFFF /* SIG test/internal use */
#define ADVERTISE_DOORSENSOR_MSG_TYPE            0xD5   /* door-sensor telemetry */
#define ADVERTISE_DOORSENSOR_SCHEMA_VERSION      0x01
#define ADVERTISE_DOORSENSOR_MAN_SPEC_DATA_LEN   11

/** Helper macro */
#define UINT16_TO_BYTES(x) { (uint8_t)(x), (uint8_t)((x) >> 8) }

// -------------------------------
// Structure that holds the door sensor advertising data

typedef struct {
  uint8_t flags_length;          /**< Length of the Flags field. */
  uint8_t flags_type;            /**< Type of the Flags field. */
  uint8_t flags;                 /**< Flags field. */
  uint8_t mandatory_data_length; /**< Length of the Manufacturer Data field. */
  uint8_t mandatory_data_type;   /**< Type of the Manufacturer Data field. */
  uint8_t company_id[2];         /**< Company ID field. */
  uint8_t msg_type;              /**< Message type (device kind). */
  uint8_t schema_version;        /**< Payload schema version. */
  uint8_t door_state;            /**< 0=closed, 1=open, 2=tamper, 0xFF=fault. */
  uint8_t battery_percent;       /**< 0-100, 0xFF=unknown. */
  uint8_t sequence[2];           /**< uint16 LE, +1 per payload update. */
  uint8_t field_strength[2];     /**< int16 LE, 0.1 mT units. */
} advertise_doorsensor_t;

#define ADVERTISE_DOORSENSOR_DATA_DEFAULT                                        \
  {                                                                              \
    .flags_length          = ADVERTISE_FLAGS_LENGTH,                             \
    .flags_type            = ADVERTISE_FLAGS_TYPE,                               \
    .flags                 = ADVERTISE_FLAGS_LE_GENERAL_DISCOVERABLE             \
                             | ADVERTISE_FLAGS_BR_EDR_NOT_SUPPORTED,             \
    .mandatory_data_length = ADVERTISE_DOORSENSOR_MAN_SPEC_DATA_LEN,             \
    .mandatory_data_type   = ADVERTISE_MANDATORY_DATA_TYPE_MANUFACTURER,         \
    .company_id            = UINT16_TO_BYTES(ADVERTISE_DOORSENSOR_COMPANY_ID),   \
    .msg_type              = ADVERTISE_DOORSENSOR_MSG_TYPE,                      \
    .schema_version        = ADVERTISE_DOORSENSOR_SCHEMA_VERSION,                \
    .door_state            = 0xFF,                                               \
    .battery_percent       = 0xFF,                                               \
    .sequence              = UINT16_TO_BYTES(0),                                 \
    .field_strength        = UINT16_TO_BYTES(0)                                  \
  }

// -------------------------------
// Structure that holds Scan Response data (real scan-response slot: no flags)

typedef struct {
  uint8_t mandatory_data_length; /**< Length of the mandata field. */
  uint8_t mandatory_data_type;   /**< Type of the mandata field. */
  uint8_t company_id[2];         /**< Company ID. */
  uint8_t firmware_id[2];        /**< Firmware ID */
  uint8_t local_name_length;     /**< Length of the local name field. */
  uint8_t local_name_type;       /**< Type of the local name field. */
  uint8_t local_name[ADVERTISE_DEVICE_NAME_LEN_MAX]; /**< Local name field. */
} advertise_scan_response_t;

#define ADVERTISE_SCAN_RESPONSE_DEFAULT                                  \
  {                                                                      \
    .mandatory_data_length = ADVERTISE_MANDATORY_DATA_LENGTH,            \
    .mandatory_data_type   = ADVERTISE_MANDATORY_DATA_TYPE_MANUFACTURER, \
    .company_id            = UINT16_TO_BYTES(ADVERTISE_COMPANY_ID),      \
    .firmware_id           = UINT16_TO_BYTES(ADVERTISE_FIRMWARE_ID),     \
    .local_name_length     = ADVERTISE_DEVICE_NAME_LEN_MAX + 1,          \
    .local_name_type       = ADVERTISE_TYPE_LOCAL_NAME,                  \
    .local_name            = ADVERTISE_DEVICE_NAME_DEFAULT_PREFIX        \
                             ADVERTISE_DEVICE_NAME_DEFAULT_SUFFIX        \
  }

// -----------------------------------------------------------------------------
// Private variables

// Advertising data structures
static advertise_doorsensor_t adv_doorsensor = ADVERTISE_DOORSENSOR_DATA_DEFAULT;
static advertise_scan_response_t adv_scan_response = ADVERTISE_SCAN_RESPONSE_DEFAULT;

// Advertising set handle allocated by Bluetooth stack
static uint8_t adv_set_handle = 0xff;

// Current advertising interval; advertise_init() programs this value
static uint32_t adv_interval_ms = 100;

// Whether advertising is currently started
static bool adv_active = false;

// -----------------------------------------------------------------------------
// Private function declarations

static void adv_set_data(void);

// -----------------------------------------------------------------------------
// Private function definitions

// Push the door sensor frame to the primary slot and the device name frame
// to the scan-response slot.
static void adv_set_data(void)
{
  sl_status_t sc;

  sc = sl_bt_legacy_advertiser_set_data(adv_set_handle,
                                        sl_bt_advertiser_advertising_data_packet,
                                        sizeof(adv_doorsensor),
                                        (uint8_t*)(&adv_doorsensor));
  app_assert_status(sc);

  sc = sl_bt_legacy_advertiser_set_data(adv_set_handle,
                                        sl_bt_advertiser_scan_response_packet,
                                        sizeof(adv_scan_response),
                                        (uint8_t*)(&adv_scan_response));
  app_assert_status(sc);
}

// -----------------------------------------------------------------------------
// Public function definitions

void advertise_init(uint32_t unique_id)
{
  sl_status_t sc;

  // Read device name from the local GATT table
  size_t local_name_length;
  // Helper buffer to hold device name string and the terminating null character
  uint8_t local_name[ADVERTISE_DEVICE_NAME_LEN_MAX + 1];
  sc = sl_bt_gatt_server_read_attribute_value(gattdb_device_name,
                                              0,
                                              sizeof(local_name) - 1,
                                              &local_name_length,
                                              local_name);
  app_log_status_error(sc);

  // Search for device name suffix
  char *suffix;
  suffix = strstr((char *)local_name, ADVERTISE_DEVICE_NAME_DEFAULT_SUFFIX);
  app_assert(suffix != NULL,
             "Device name substring cannot be found: %s" APP_LOG_NL,
             (char *)local_name);

  // Update Scan Response data
  (void)snprintf(suffix,
                 strlen(ADVERTISE_DEVICE_NAME_DEFAULT_SUFFIX) + 1,
                 ADVERTISE_DEVICE_NAME_FORMAT_STRING,
                 (int)(unique_id & 0xFFFF));
  (void)memcpy(adv_scan_response.local_name,
               local_name,
               local_name_length + 1);
  adv_scan_response.local_name_length = local_name_length + 1;

  // Create an advertising set
  sc = sl_bt_advertiser_create_set(&adv_set_handle);
  app_assert_status(sc);

  // Set the initial advertising interval
  sc = sl_bt_advertiser_set_timing(
    adv_set_handle,          // advertising set handle
    adv_interval_ms * 8 / 5, // min. adv. interval (milliseconds * 1.6)
    adv_interval_ms * 8 / 5, // max. adv. interval (milliseconds * 1.6)
    0,   // adv. duration
    0);  // max. num. adv. events
  app_assert_status(sc);
  // Start advertising
  advertise_start();
  app_log_info("Started advertising as '%s'" APP_LOG_NL, (char *)local_name);
}

void advertise_start(void)
{
  sl_status_t sc;

  // Set advertising and scan-response data
  adv_set_data();

  // Turn on advertising LED (debug aid; only when not running from battery)
  if (!sl_power_supply_is_low_power()) {
    adv_led_turn_on();
  }

  // Start advertising and enable connections
  sc = sl_bt_legacy_advertiser_start(adv_set_handle,
                                     sl_bt_legacy_advertiser_connectable);
  app_assert_status(sc);
  adv_active = true;
}

void advertise_stop(void)
{
  sl_status_t sc;
  // Stop advertising
  sc = sl_bt_advertiser_stop(adv_set_handle);
  app_assert_status(sc);
  adv_active = false;

  // Turn off advertising LED
  adv_led_turn_off();
}

void advertise_set_doorsensor_data(uint8_t door_state,
                                   uint8_t battery_percent,
                                   uint16_t sequence,
                                   int16_t field_strength)
{
  sl_status_t sc;

  adv_doorsensor.door_state = door_state;
  adv_doorsensor.battery_percent = battery_percent;
  adv_doorsensor.sequence[0] = (uint8_t)sequence;
  adv_doorsensor.sequence[1] = (uint8_t)(sequence >> 8);
  adv_doorsensor.field_strength[0] = (uint8_t)field_strength;
  adv_doorsensor.field_strength[1] = (uint8_t)((uint16_t)field_strength >> 8);

  // Buffer swap only, no radio cost; takes effect at the next advertising
  // event. Before the set exists, the data is picked up by advertise_start().
  if (adv_set_handle != 0xff) {
    sc = sl_bt_legacy_advertiser_set_data(adv_set_handle,
                                          sl_bt_advertiser_advertising_data_packet,
                                          sizeof(adv_doorsensor),
                                          (uint8_t*)(&adv_doorsensor));
    app_assert_status(sc);
  }
}

void advertise_set_interval_ms(uint32_t interval_ms)
{
  sl_status_t sc;

  if (interval_ms == adv_interval_ms) {
    return;
  }
  adv_interval_ms = interval_ms;

  if (adv_set_handle == 0xff) {
    return; // advertise_init() will program the interval
  }

  // Timing only takes effect on (re)start, so bounce the advertiser if it is
  // running. If a connection is open (advertising already stopped), the new
  // timing applies at the advertise_start() on connection close.
  if (adv_active) {
    sc = sl_bt_advertiser_stop(adv_set_handle);
    app_assert_status(sc);
  }
  sc = sl_bt_advertiser_set_timing(adv_set_handle,
                                   interval_ms * 8 / 5,
                                   interval_ms * 8 / 5,
                                   0,
                                   0);
  app_assert_status(sc);
  if (adv_active) {
    sc = sl_bt_legacy_advertiser_start(adv_set_handle,
                                       sl_bt_legacy_advertiser_connectable);
    app_assert_status(sc);
  }
}
