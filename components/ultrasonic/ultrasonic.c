#include "ultrasonic.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

#define US_TRIG_PIN GPIO_NUM_12
#define US_ECHO_LEFT GPIO_NUM_27
#define US_ECHO_LEFT_CENTER GPIO_NUM_13
#define US_ECHO_RIGHT_CENTER GPIO_NUM_26
#define US_ECHO_RIGHT GPIO_NUM_14

#define US_NUM_SENSORS 4
#define US_TIMEOUT_US 30000ULL
#define US_MAX_RANGE_CM 400.0f

typedef struct {
    gpio_num_t pin;
    uint64_t rise_time_us;
    uint64_t fall_time_us;
    bool rising_captured;
    bool measurement_ready;
    float last_distance_cm;
} us_channel_t;

static us_channel_t channels[US_NUM_SENSORS] = {
    { .pin = US_ECHO_LEFT, .last_distance_cm = US_MAX_RANGE_CM },
    { .pin = US_ECHO_LEFT_CENTER, .last_distance_cm = US_MAX_RANGE_CM },
    { .pin = US_ECHO_RIGHT_CENTER, .last_distance_cm = US_MAX_RANGE_CM },
    { .pin = US_ECHO_RIGHT, .last_distance_cm = US_MAX_RANGE_CM }
};

static portMUX_TYPE us_mux = portMUX_INITIALIZER_UNLOCKED;
static uint64_t last_trigger_us = 0;

static void IRAM_ATTR echo_isr_handler(void *arg)
{
    int idx = (int)(intptr_t)arg;
    uint64_t now = esp_timer_get_time();
    int level = gpio_get_level(channels[idx].pin);

    portENTER_CRITICAL_ISR(&us_mux);
    if (level == 1) {
        channels[idx].rise_time_us = now;
        channels[idx].rising_captured = true;
        channels[idx].measurement_ready = false;
    } else if (channels[idx].rising_captured) {
        channels[idx].fall_time_us = now;
        channels[idx].rising_captured = false;
        channels[idx].measurement_ready = true;
    }
    portEXIT_CRITICAL_ISR(&us_mux);
}

void init_ultrasonic_sensors(void)
{
    gpio_config_t trig_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << US_TRIG_PIN),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE
    };
    gpio_config(&trig_conf);
    gpio_set_level(US_TRIG_PIN, 0);

    gpio_config_t echo_conf = {
        .intr_type = GPIO_INTR_ANYEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << US_ECHO_LEFT) | (1ULL << US_ECHO_LEFT_CENTER) |
                        (1ULL << US_ECHO_RIGHT_CENTER) | (1ULL << US_ECHO_RIGHT),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE
    };
    gpio_config(&echo_conf);

    esp_err_t isr_err = gpio_install_isr_service(0);
    if (isr_err != ESP_OK && isr_err != ESP_ERR_INVALID_STATE) {
        return;
    }

    for (int i = 0; i < US_NUM_SENSORS; i++) {
        gpio_isr_handler_add(channels[i].pin, echo_isr_handler, (void *)(intptr_t)i);
    }
}

void ultrasonic_trigger(void)
{
    uint64_t now = esp_timer_get_time();

    portENTER_CRITICAL(&us_mux);
    for (int i = 0; i < US_NUM_SENSORS; i++) {
        channels[i].rising_captured = false;
        channels[i].measurement_ready = false;
    }
    last_trigger_us = now;
    portEXIT_CRITICAL(&us_mux);

    gpio_set_level(US_TRIG_PIN, 1);
    esp_rom_delay_us(10);
    gpio_set_level(US_TRIG_PIN, 0);
}

bool read_distances(float distances[4])
{
    uint64_t now = esp_timer_get_time();
    bool all_fresh = true;

    portENTER_CRITICAL(&us_mux);
    bool timed_out = (now - last_trigger_us) > US_TIMEOUT_US;

    for (int i = 0; i < US_NUM_SENSORS; i++) {
        if (channels[i].measurement_ready &&
            channels[i].fall_time_us > channels[i].rise_time_us) {
            uint64_t pulse_us = channels[i].fall_time_us - channels[i].rise_time_us;
            channels[i].last_distance_cm = (float)pulse_us * 0.017f;
        } else if (timed_out) {
            channels[i].last_distance_cm = US_MAX_RANGE_CM;
        } else {
            all_fresh = false;
        }
        distances[i] = channels[i].last_distance_cm;
    }
    portEXIT_CRITICAL(&us_mux);

    return all_fresh;
}