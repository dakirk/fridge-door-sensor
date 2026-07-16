/***************************************************************************//**
 * @file
 * @brief Fridge door sensor logic (Si7210 Hall sensor + BLE broadcast)
 ******************************************************************************/

#ifndef DOOR_SENSOR_H
#define DOOR_SENSOR_H

/***************************************************************************//**
 * Initialize the door sensor module.
 *
 * Takes exclusive ownership of the Si7210 Hall sensor, pushes the first
 * advertisement payload and starts the periodic sampling timer. Call from the
 * system_boot event handler, after advertise_init() — updating advertisement
 * data requires a booted Bluetooth stack.
 ******************************************************************************/
void door_sensor_init(void);

#endif // DOOR_SENSOR_H
