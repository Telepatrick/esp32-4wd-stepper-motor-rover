/** @file
 * @brief Measure distances using the rover's four ultrasonic sensors.
 */

#pragma once

#include <stdbool.h>

/**
 * @brief Configure the shared TRIG output and the four ECHO interrupts.
 * Call before starting measurements.
 */
void init_ultrasonic_sensors(void);
/** @brief Send a shared TRIG pulse and start a new measurement cycle. */
void ultrasonic_trigger(void);
/**
 * @brief Read distances for the current measurement cycle.
 *
 * @param[out] distances Four distances in centimeters, ordered left,
 * left-center, right-center, and right. Pending channels retain their
 * previous values. Channels that time out report 400 cm.
 * @return true once all channels have a valid echo or have timed out,
 * false while any channel is still pending.
 */
bool read_distances(float distances[4]);
