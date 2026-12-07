#pragma once

#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

typedef struct {
    bool detected;
    int difference;
    int adc;
    int baseline;
} metal_event_t;

void metal_detector_init(void);
void metal_detector_calibrate(void);
void metal_detector_start(QueueHandle_t event_queue);
bool metal_detector_is_detected(void);
int metal_detector_get_adc(void);
int metal_detector_get_baseline(void);
int metal_detector_get_difference(void);