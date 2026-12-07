#pragma once

#include <stdbool.h>

void init_ultrasonic_sensors(void);
void ultrasonic_trigger(void);
bool read_distances(float distances[4]);