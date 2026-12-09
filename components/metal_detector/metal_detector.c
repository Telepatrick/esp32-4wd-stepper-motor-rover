#include "metal_detector.h"

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#ifdef ROVER_DEBUG_LOGS
#define LOG_LOCAL_LEVEL ESP_LOG_INFO
#else
#define LOG_LOCAL_LEVEL ESP_LOG_NONE
#endif
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

static const char *const TAG = "metal_detector";

#define COIL_PIN GPIO_NUM_5
#define SENSOR_PIN ADC_CHANNEL_3
#define BUZZER_PIN GPIO_NUM_17

#define PULSE_US 40
#define SAMPLE_DELAY_US 2

#define BASELINE_SAMPLES 100

#define MEASURE_COUNT 5
#define MEASURE_INTERVAL_MS 20

#define METAL_THRESHOLD 25

#define METAL_CONFIRMATIONS 5
#define METAL_WINDOW 5

#define BASELINE_TRACKING_DIVIDER 64

#define BUZZER_FREQUENCY 2000
#define BUZZER_DUTY 128

#define BEEP_ON_MS 100
#define BEEP_OFF_MS 150

static adc_oneshot_unit_handle_t adc_handle;
static portMUX_TYPE measure_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE state_mux = portMUX_INITIALIZER_UNLOCKED;

static QueueHandle_t target_queue = NULL;

static int baseline = 0;
static int current_adc = 0;
static int current_difference = 0;
static bool metal_detected = false;

static void buzzer_on(void)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, BUZZER_DUTY);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void buzzer_off(void)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void init_coil(void)
{
    gpio_config_t config = {
        .pin_bit_mask = 1ULL << COIL_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    gpio_config(&config);
    gpio_set_level(COIL_PIN, 0);
}

static void init_adc(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    adc_oneshot_new_unit(&unit_config, &adc_handle);

    adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12
    };

    adc_oneshot_config_channel(adc_handle, SENSOR_PIN, &channel_config);
}

static void init_buzzer(void)
{
    ledc_timer_config_t timer_config = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz = BUZZER_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ledc_timer_config(&timer_config);

    ledc_channel_config_t channel_config = {
        .gpio_num = BUZZER_PIN,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0
    };

    ledc_channel_config(&channel_config);
    buzzer_off();
}

static int measure(void)
{
    int adc = 0;

    portENTER_CRITICAL(&measure_mux);
    gpio_set_level(COIL_PIN, 1);
    esp_rom_delay_us(PULSE_US);
    gpio_set_level(COIL_PIN, 0);
    esp_rom_delay_us(SAMPLE_DELAY_US);
    portEXIT_CRITICAL(&measure_mux);

    adc_oneshot_read(adc_handle, SENSOR_PIN, &adc);

    return adc;
}

static int measure_best(void)
{
    int adc = measure();

    for (int i = 1; i < MEASURE_COUNT; i++) {
        vTaskDelay(pdMS_TO_TICKS(MEASURE_INTERVAL_MS));

        int current = measure();
        if (current < adc) {
            adc = current;
        }
    }

    return adc;
}

void metal_detector_calibrate(void)
{
    ESP_LOGI(TAG, "Calibrating metal detector...");

    long sum = 0;
    for (int i = 0; i < BASELINE_SAMPLES; i++) {
        int adc = measure_best();
        sum += adc;
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    int avg = (int)(sum / BASELINE_SAMPLES);
    portENTER_CRITICAL(&state_mux);
    baseline = avg;
    portEXIT_CRITICAL(&state_mux);

    ESP_LOGI(TAG, "Baseline = %d. Calibration complete.", avg);
}

static void detector_task(void *pvParameters)
{
    (void)pvParameters;

    uint8_t metal_history[METAL_WINDOW] = {0};
    uint8_t metal_history_index = 0;
    uint64_t buzzer_timer = 0;
    bool buzzer_on_state = false;
    bool prev_detected = false;

    while (1) {
        int adc = measure_best();

        portENTER_CRITICAL(&state_mux);
        int local_base = baseline;
        int difference = local_base - adc;
        portEXIT_CRITICAL(&state_mux);

        bool metal_signal = difference >= METAL_THRESHOLD;

        metal_history[metal_history_index] = metal_signal ? 1 : 0;
        metal_history_index = (metal_history_index + 1) % METAL_WINDOW;

        uint8_t confirmations = 0;
        for (int i = 0; i < METAL_WINDOW; i++) {
            confirmations += metal_history[i];
        }

        bool detected = confirmations >= METAL_CONFIRMATIONS;

        if (!detected) {
            local_base += (adc - local_base) / BASELINE_TRACKING_DIVIDER;
        }

        portENTER_CRITICAL(&state_mux);
        current_adc = adc;
        current_difference = difference;
        baseline = local_base;
        metal_detected = detected;
        portEXIT_CRITICAL(&state_mux);

        if (detected != prev_detected && target_queue != NULL) {
            metal_event_t evt = {
                .detected = detected,
                .difference = difference,
                .adc = adc,
                .baseline = local_base
            };
            xQueueSend(target_queue, &evt, 0);
        }

        uint64_t now_ms = esp_timer_get_time() / 1000;

        if (detected) {
            if (!prev_detected) {
                buzzer_on_state = true;
                buzzer_timer = now_ms;
                buzzer_on();
            } else if (buzzer_on_state) {
                if (now_ms - buzzer_timer >= BEEP_ON_MS) {
                    buzzer_on_state = false;
                    buzzer_timer = now_ms;
                    buzzer_off();
                }
            } else {
                if (now_ms - buzzer_timer >= BEEP_OFF_MS) {
                    buzzer_on_state = true;
                    buzzer_timer = now_ms;
                    buzzer_on();
                }
            }
        } else {
            buzzer_on_state = false;
            buzzer_timer = now_ms;
            buzzer_off();
        }

        prev_detected = detected;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void metal_detector_init(void)
{
    init_coil();
    init_adc();
    init_buzzer();
}

void metal_detector_start(QueueHandle_t event_queue)
{
    target_queue = event_queue;
    vTaskDelay(pdMS_TO_TICKS(2000));
    metal_detector_calibrate();
    xTaskCreate(detector_task, "metal_detector", 4096, NULL, 3, NULL);
}

bool metal_detector_is_detected(void)
{
    portENTER_CRITICAL(&state_mux);
    bool val = metal_detected;
    portEXIT_CRITICAL(&state_mux);
    return val;
}

int metal_detector_get_adc(void)
{
    portENTER_CRITICAL(&state_mux);
    int val = current_adc;
    portEXIT_CRITICAL(&state_mux);
    return val;
}

int metal_detector_get_baseline(void)
{
    portENTER_CRITICAL(&state_mux);
    int val = baseline;
    portEXIT_CRITICAL(&state_mux);
    return val;
}

int metal_detector_get_difference(void)
{
    portENTER_CRITICAL(&state_mux);
    int val = current_difference;
    portEXIT_CRITICAL(&state_mux);
    return val;
}
