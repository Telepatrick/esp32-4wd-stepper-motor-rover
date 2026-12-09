/** @file
 * @brief Control the rover's stepper motor drivers.
 */

#pragma once

/**
 * @brief Configure the STEP, DIR, and enable pins and initialize the step timers.
 * Call before issuing motor commands.
 */
void init_motor_system(void);
/** @brief Enable the drivers and start driving forward. */
void forward(void);
/** @brief Enable the drivers and start driving backward. */
void backward(void);
/** @brief Enable the drivers and turn left in place. */
void turn_left(void);
/** @brief Enable the drivers and turn right in place. */
void turn_right(void);
/** @brief Enable both motor drivers through their shared enable signal. */
void motor_on(void);
/** @brief Disable both motor drivers while leaving the step timers in their current state. */
void motor_off(void);
/** @brief Stop both step timers and disable the motor drivers. */
void stop_rover(void);
