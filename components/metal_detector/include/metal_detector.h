/** @file
 * @brief Calibrate and read the rover's pulse-induction metal detector.
 */

#pragma once

#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

/** @brief Event sent when the confirmed metal detection state changes. */
typedef struct {
    bool detected; /**< Confirmed detection state. */
    int difference; /**< Baseline minus reading, in ADC counts. */
    int adc; /**< Detector reading in ADC counts. */
    int baseline; /**< Baseline after the tracking update, in ADC counts. */
} metal_event_t;

/** @brief Configure the coil output, ADC input, and buzzer before calibration or startup. */
void metal_detector_init(void);
/**
 * @brief Establish the initial ADC baseline by averaging 100 measurements.
 *
 * Each measurement uses the lowest of five ADC readings.
 * Keep metal away from the coil during calibration.
 */
void metal_detector_calibrate(void);
/**
 * @brief Calibrate the detector and start its FreeRTOS task after initialization.
 *
 * @param event_queue Queue for metal_event_t items, or NULL to omit events.
 * Keep the queue valid while the task is running.
 */
void metal_detector_start(QueueHandle_t event_queue);
/** @brief Return true if the latest detector state confirms metal. */
bool metal_detector_is_detected(void);
/** @brief Return the latest detector reading in raw ADC counts. */
int metal_detector_get_adc(void);
/** @brief Return the current baseline in raw ADC counts. */
int metal_detector_get_baseline(void);
/** @brief Return the latest baseline-minus-reading difference in ADC counts. */
int metal_detector_get_difference(void);
