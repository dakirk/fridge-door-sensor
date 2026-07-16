/***************************************************************************//**
 * @file
 * @brief Fridge door sensor logic (Si7210 Hall sensor + BLE broadcast)
 *
 * Owns the Si7210 Hall sensor exclusively: samples it every
 * DOOR_SENSOR_SAMPLE_PERIOD_MS from an EM2-capable app_timer, derives the
 * door state (magnet near = closed), and keeps the door-sensor advertisement
 * payload fresh via the advertise module. Also drives the adaptive
 * advertising interval: fast while the door is open or has recently changed
 * state, slow "still-alive" heartbeat while closed and settled, always-fast
 * on USB power.
 *
 * On USB power only, state changes are logged to the VCOM serial port and the
 * four RGB LEDs show the current state (green=closed, red=anything else).
 ******************************************************************************/

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "sl_status.h"
#include "app_timer.h"
#include "app_log.h"
#include "app_assert.h"
#include "sl_sensor_hall.h"
#include "sl_power_supply.h"
#include "board.h"
#include "advertise.h"
#include "door_sensor.h"

// -----------------------------------------------------------------------------
// Configuration

// Hall sensor sampling period. Sets the reaction time to door movement.
#define DOOR_SENSOR_SAMPLE_PERIOD_MS    2000

// Refresh the payload (seq++, battery) every N ticks even without a state
// change, so the Pi can tell a stale-but-alive sensor from a dead one.
#define DOOR_SENSOR_HEARTBEAT_TICKS     30   // ~60 s

// Keep advertising fast for N ticks after a transition into or out of OPEN,
// so the Pi promptly sees CLOSED again and can clear an alert. FAULT/TAMPER
// deliberately do NOT trigger fast advertising: on a sagging battery those
// are usually corrupted Si7210 reads, and switching to fast mode would add
// radio load — more voltage sag, more corruption (a feedback loop).
#define DOOR_SENSOR_SETTLE_TICKS        15   // ~30 s

// Advertising intervals (see PLAN.md §1.2)
#define DOOR_SENSOR_ADV_USB_MS          100
#define DOOR_SENSOR_ADV_FAST_MS         2000
#define DOOR_SENSOR_ADV_SLOW_MS         10240 // BLE legacy advertising maximum

// Battery EMA smoothing weight: smoothed += (raw - smoothed) / N
#define DOOR_SENSOR_BATTERY_EMA_WEIGHT  8.0f

// RGB LED brightness for the USB-only door state display: 10% of full scale
#define DOOR_SENSOR_RGB_BRIGHTNESS      26

// Advertised door states (payload byte; see PLAN.md §1.1)
#define DOOR_STATE_CLOSED               0x00
#define DOOR_STATE_OPEN                 0x01
#define DOOR_STATE_TAMPER               0x02
#define DOOR_STATE_FAULT                0xFF
// Internal only, never advertised: forces the first sample to count as a
// state change (payload push, log line, LED update).
#define DOOR_STATE_UNKNOWN              0xFE

// -----------------------------------------------------------------------------
// Private variables

static app_timer_t door_timer;
static uint8_t door_state = DOOR_STATE_UNKNOWN;
static uint16_t sequence = 0;
static float battery_ema = -1.0f; // negative = unseeded
static uint8_t heartbeat_countdown = 1; // push payload on the first tick
static uint8_t settle_countdown = 0;

// -----------------------------------------------------------------------------
// Private function definitions

static const char *door_state_name(uint8_t state)
{
  switch (state) {
    case DOOR_STATE_CLOSED:
      return "CLOSED";
    case DOOR_STATE_OPEN:
      return "OPEN";
    case DOOR_STATE_TAMPER:
      return "TAMPER";
    case DOOR_STATE_FAULT:
      return "FAULT";
    default:
      return "UNKNOWN";
  }
}

static uint8_t battery_percent_smoothed(void)
{
  // No battery to report on USB power.
  if (!sl_power_supply_is_low_power()) {
    return 0xFF;
  }
  // Single ADC samples are noisy (coarse CR2032 table + voltage sag);
  // smooth them across heartbeats.
  uint8_t raw = sl_power_supply_get_battery_level();
  if (battery_ema < 0.0f) {
    battery_ema = (float)raw;
  } else {
    battery_ema += ((float)raw - battery_ema) / DOOR_SENSOR_BATTERY_EMA_WEIGHT;
  }
  return (uint8_t)lroundf(battery_ema);
}

static int16_t field_to_deci_mt(float field_strength)
{
  float deci_mt = field_strength * 10.0f;
  if (deci_mt > INT16_MAX) {
    deci_mt = INT16_MAX;
  } else if (deci_mt < INT16_MIN) {
    deci_mt = INT16_MIN;
  }
  return (int16_t)lroundf(deci_mt);
}

// USB-only debug feedback: RGB LEDs mirror the door state. Reasserted every
// tick, which also recovers from rgb_led_deinit() after a debug disconnect
// and (deliberately) overrides colors set via the RGB GATT service.
static void door_rgb_update(void)
{
  if (sl_power_supply_is_low_power()) {
    return; // rgb_led_set() would power up the LED rail; keep it off
  }
  if (door_state == DOOR_STATE_CLOSED) {
    rgb_led_set(BOARD_RGBLED_MASK, 0, DOOR_SENSOR_RGB_BRIGHTNESS, 0); // green
  } else {
    rgb_led_set(BOARD_RGBLED_MASK, DOOR_SENSOR_RGB_BRIGHTNESS, 0, 0); // red: anything
                                                // not closed should look wrong
  }
}

static void door_timer_cb(app_timer_t *timer, void *data)
{
  (void)timer;
  (void)data;

  float field_strength = 0.0f;
  bool alert = false;
  bool tamper = false;
  uint8_t new_state;

  sl_status_t sc = sl_sensor_hall_get(&field_strength, &alert, &tamper);
  if (sc != SL_STATUS_OK) {
    new_state = DOOR_STATE_FAULT;
  } else if (tamper) {
    new_state = DOOR_STATE_TAMPER;
  } else {
    // Magnet near (field above alert threshold, hysteresis in driver) = closed
    new_state = alert ? DOOR_STATE_CLOSED : DOOR_STATE_OPEN;
  }

  bool state_changed = (new_state != door_state);
  if (state_changed) {
    if (!sl_power_supply_is_low_power()) {
      app_log_info("Door sensor: %s -> %s (field %.1f mT, seq %u)" APP_LOG_NL,
                   door_state_name(door_state),
                   door_state_name(new_state),
                   field_strength,
                   (unsigned int)(uint16_t)(sequence + 1));
    }
    bool involves_open = (new_state == DOOR_STATE_OPEN)
                         || (door_state == DOOR_STATE_OPEN);
    door_state = new_state;
    if (involves_open) {
      settle_countdown = DOOR_SENSOR_SETTLE_TICKS;
    }
  } else if (settle_countdown > 0) {
    settle_countdown--;
  }

  if (heartbeat_countdown > 0) {
    heartbeat_countdown--;
  }
  if (state_changed || heartbeat_countdown == 0) {
    sequence++;
    advertise_set_doorsensor_data(door_state,
                                  battery_percent_smoothed(),
                                  sequence,
                                  field_to_deci_mt(field_strength));
    heartbeat_countdown = DOOR_SENSOR_HEARTBEAT_TICKS;
  }

  // Adaptive advertising interval (no-op when unchanged). Only OPEN warrants
  // fast advertising; CLOSED, FAULT and TAMPER ride the slow heartbeat.
  uint32_t interval_ms;
  if (!sl_power_supply_is_low_power()) {
    interval_ms = DOOR_SENSOR_ADV_USB_MS;
  } else if (door_state == DOOR_STATE_OPEN || settle_countdown > 0) {
    interval_ms = DOOR_SENSOR_ADV_FAST_MS;
  } else {
    interval_ms = DOOR_SENSOR_ADV_SLOW_MS;
  }
  advertise_set_interval_ms(interval_ms);

  door_rgb_update();
}

// -----------------------------------------------------------------------------
// Public function definitions

void door_sensor_init(void)
{
  sl_status_t sc;

  sc = sl_sensor_hall_init();
  if (sc != SL_STATUS_OK) {
    // Keep going: the timer keeps polling and advertises DOOR_STATE_FAULT,
    // which the Pi can surface.
    app_log_warning("Door sensor: Hall sensor initialization failed." APP_LOG_NL);
  }

  // Take the first sample immediately (pushes the initial payload and sets
  // the advertising interval), then sample periodically.
  door_timer_cb(NULL, NULL);
  sc = app_timer_start(&door_timer,
                       DOOR_SENSOR_SAMPLE_PERIOD_MS,
                       door_timer_cb,
                       NULL,
                       true);
  app_assert_status(sc);
}
