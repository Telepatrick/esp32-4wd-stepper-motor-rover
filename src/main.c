/**
 * @file
 * @brief Starts the rover's FreeRTOS tasks and coordinates navigation.
 *
 * The navigation state machine consumes ultrasonic and metal detector events
 * to control forward motion, obstacle avoidance, and recovery after detecting
 * metal.
 */

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#ifdef ROVER_DEBUG_LOGS
#define LOG_LOCAL_LEVEL ESP_LOG_INFO
#else
#define LOG_LOCAL_LEVEL ESP_LOG_NONE
#endif
#include "esp_log.h"
#include "esp_timer.h"
#include "motor_control.h"
#include "ultrasonic.h"
#include "metal_detector.h"

static const char *const TAG = "rover";

#define SAFE_DISTANCE_CM 20.0f

#define METAL_ALERT_STOP_MS 1500
#define METAL_REVERSE_MS 16200
#define METAL_TURN_MS 21600
#define METAL_MEMORY_MS 15000ULL 

#define SONAR_CYCLE_MS 60
#define SONAR_TIMEOUT_US 300000LL
#define NAV_QUEUE_LEN 16

typedef enum {
    NAV_EVT_SONAR_READY = 0,
    NAV_EVT_METAL_STATE
} nav_event_type_t;

/**
 * @brief Event sent to the navigation task through its FreeRTOS queue.
 *
 * The type field selects the active payload: sonar distances or a change in
 * the metal detector's confirmed state.
 */
typedef struct {
    nav_event_type_t type;
    union {
        struct {
            float distances[4];
            int64_t sampled_at_us; /**< Sample timestamp in microseconds, used to reject stale sonar readings. */
        } sonar;
        metal_event_t metal;
    };
} nav_event_t;

typedef enum {
    STATE_FORWARD = 0,
    STATE_METAL_ALERT,
    STATE_METAL_REVERSE,
    STATE_METAL_TURN,
    STATE_OBSTACLE_TURN,
    STATE_STOPPED
} rover_state_t;

typedef enum {
    TURN_DIR_NONE = 0,
    TURN_DIR_LEFT,
    TURN_DIR_RIGHT
} turn_dir_t;


static QueueHandle_t nav_queue = NULL;
static QueueHandle_t metal_raw_queue = NULL;
static int64_t maneuver_deadline_us = 0;

static rover_state_t current_state = STATE_STOPPED;
static float latest_distances[4] = {400.0f, 400.0f, 400.0f, 400.0f};

static turn_dir_t last_metal_turn_dir = TURN_DIR_NONE;
static uint64_t last_metal_clear_ms = 0;
static uint8_t consecutive_metal_hits = 0;

static void start_maneuver_timer(uint32_t duration_ms)
{
    maneuver_deadline_us = esp_timer_get_time() + (int64_t)duration_ms * 1000;
}

static bool any_obstacle(const float d[4])
{
    for (int i = 0; i < 4; i++) {
        if (d[i] > 0.0f && d[i] < SAFE_DISTANCE_CM) {
            return true;
        }
    }
    return false;
}

static void sonar_task(void *pvParameters)
{
    (void)pvParameters;

    while (1) {
        ultrasonic_trigger();
        vTaskDelay(pdMS_TO_TICKS(SONAR_CYCLE_MS));

        nav_event_t evt = {
            .type = NAV_EVT_SONAR_READY
        };
        evt.sonar.sampled_at_us = esp_timer_get_time();
        if (read_distances(evt.sonar.distances)) {
            xQueueSend(nav_queue, &evt, 0);
        }
    }
}

static void metal_bridge_task(void *pvParameters)
{
    (void)pvParameters;
    metal_event_t m_evt;

    while (1) {
        if (xQueueReceive(metal_raw_queue, &m_evt, portMAX_DELAY) == pdTRUE) {
            nav_event_t evt = {
                .type = NAV_EVT_METAL_STATE,
                .metal = m_evt
            };
            xQueueSend(nav_queue, &evt, portMAX_DELAY);
        }
    }
}

static void enter_metal_alert(int diff)
{
    stop_rover();
    ESP_LOGI(TAG, "Metal detected (diff: %d), holding for %d ms", diff, METAL_ALERT_STOP_MS);
    current_state = STATE_METAL_ALERT;
    start_maneuver_timer(METAL_ALERT_STOP_MS);
}

static void navigation_task(void *pvParameters)
{
    (void)pvParameters;
    nav_event_t evt;

    int64_t last_sonar_us = 0;
#ifdef ROVER_DEBUG_LOGS
    const int64_t log_interval_us = 250000;
    int64_t last_log_us = 0;
#endif

    while (1) {
        bool received = xQueueReceive(nav_queue, &evt,
                                      pdMS_TO_TICKS(SONAR_CYCLE_MS)) == pdTRUE;
        int64_t now_us = esp_timer_get_time();
        if (current_state != STATE_STOPPED &&
            now_us - last_sonar_us >= SONAR_TIMEOUT_US) {
            stop_rover();
            current_state = STATE_STOPPED;
            maneuver_deadline_us = 0;
            last_metal_turn_dir = TURN_DIR_NONE;
            ESP_LOGW(TAG, "Sonar updates timed out. Rover stopped.");
            continue;
        }

        bool fresh_sonar = received && evt.type == NAV_EVT_SONAR_READY &&
                           now_us - evt.sonar.sampled_at_us < SONAR_TIMEOUT_US;

        if (fresh_sonar) {
            last_sonar_us = evt.sonar.sampled_at_us;
            for (int i = 0; i < 4; i++) {
                latest_distances[i] = evt.sonar.distances[i];
            }
#ifdef ROVER_DEBUG_LOGS
            if (last_sonar_us - last_log_us >= log_interval_us) {
                last_log_us = last_sonar_us;
                ESP_LOGI(TAG, "[ST:%d] S1:%.1f S2:%.1f S3:%.1f S4:%.1f | MD_DIFF:%d",
                         current_state,
                         latest_distances[0], latest_distances[1],
                         latest_distances[2], latest_distances[3],
                         metal_detector_get_difference());
            }
#endif
        }

        bool metal_detected = received && evt.type == NAV_EVT_METAL_STATE &&
                              evt.metal.detected;
        bool maneuver_expired = maneuver_deadline_us != 0 &&
                                now_us >= maneuver_deadline_us;

        switch (current_state) {
            case STATE_STOPPED:
                if (fresh_sonar) {
                    if (metal_detector_is_detected()) {
                        enter_metal_alert(metal_detector_get_difference());
                    } else if (!any_obstacle(latest_distances)) {
                        forward();
                        current_state = STATE_FORWARD;
                    }
                }
                break;

            case STATE_FORWARD:
                if (metal_detected) {
                    enter_metal_alert(evt.metal.difference);
                } else if (fresh_sonar && any_obstacle(latest_distances)) {
                    float left_min = (latest_distances[0] < latest_distances[1]) ? latest_distances[0] : latest_distances[1];
                    float right_min = (latest_distances[2] < latest_distances[3]) ? latest_distances[2] : latest_distances[3];

                    if (left_min < right_min) {
                        ESP_LOGI(TAG, "Obstacle on the LEFT! Turning RIGHT...");
                        turn_right();
                    } else {
                        ESP_LOGI(TAG, "Obstacle on the RIGHT! Turning LEFT...");
                        turn_left();
                    }
                    current_state = STATE_OBSTACLE_TURN;
                }
                break;

            case STATE_METAL_ALERT:
                if (maneuver_expired) {
                    ESP_LOGI(TAG, "Reversing (~20 cm)...");
                    backward();
                    current_state = STATE_METAL_REVERSE;
                    start_maneuver_timer(METAL_REVERSE_MS);
                }
                break;

            case STATE_METAL_REVERSE:
                if (maneuver_expired) {
                    uint64_t now_ms = esp_timer_get_time() / 1000ULL;
                    bool same_object = (last_metal_turn_dir != TURN_DIR_NONE) &&
                                       ((now_ms - last_metal_clear_ms) < METAL_MEMORY_MS);

                    turn_dir_t chosen_dir;

                    if (same_object) {
                        chosen_dir = last_metal_turn_dir;
                        consecutive_metal_hits++;
                        ESP_LOGI(TAG, "Same metal zone (hit #%u): keeping direction %s",
                                 (unsigned)consecutive_metal_hits,
                                 (chosen_dir == TURN_DIR_RIGHT) ? "RIGHT" : "LEFT");
                    } else {
                        float left_min = (latest_distances[0] < latest_distances[1]) ? latest_distances[0] : latest_distances[1];
                        float right_min = (latest_distances[2] < latest_distances[3]) ? latest_distances[2] : latest_distances[3];

                        chosen_dir = (left_min < right_min) ? TURN_DIR_RIGHT : TURN_DIR_LEFT;
                        last_metal_turn_dir = chosen_dir;
                        consecutive_metal_hits = 1;
                        ESP_LOGI(TAG, "New metal zone: turning %s (L:%.1f R:%.1f)",
                                 (chosen_dir == TURN_DIR_RIGHT) ? "RIGHT" : "LEFT",
                                 left_min, right_min);
                    }

                    if (chosen_dir == TURN_DIR_RIGHT) {
                        turn_right();
                    } else {
                        turn_left();
                    }

                    uint32_t turn_duration = METAL_TURN_MS + (consecutive_metal_hits - 1) * (METAL_TURN_MS / 4);
                    current_state = STATE_METAL_TURN;
                    start_maneuver_timer(turn_duration);
                }
                break;

            case STATE_METAL_TURN:
                if (maneuver_expired) {
                    maneuver_deadline_us = 0;
                    last_metal_clear_ms = esp_timer_get_time() / 1000ULL;
                    ESP_LOGI(TAG, "Maneuver complete. Moving forward.");
                    forward();
                    current_state = STATE_FORWARD;
                }
                break;

            case STATE_OBSTACLE_TURN:
                if (metal_detected) {
                    enter_metal_alert(evt.metal.difference);
                } else if (fresh_sonar && !any_obstacle(latest_distances)) {
                    ESP_LOGI(TAG, "Path is clear. Resuming forward motion.");
                    forward();
                    current_state = STATE_FORWARD;
                }
                break;
        }
    }
}

void app_main(void)
{
    nav_queue = xQueueCreate(NAV_QUEUE_LEN, sizeof(nav_event_t));
    metal_raw_queue = xQueueCreate(8, sizeof(metal_event_t));

    init_motor_system();
    init_ultrasonic_sensors();
    metal_detector_init();

    metal_detector_start(metal_raw_queue);

    xTaskCreate(sonar_task, "sonar_task", 3072, NULL, 2, NULL);
    xTaskCreate(metal_bridge_task, "metal_bridge", 2048, NULL, 3, NULL);
    xTaskCreate(navigation_task, "nav_fsm", 4096, NULL, 4, NULL);
}
