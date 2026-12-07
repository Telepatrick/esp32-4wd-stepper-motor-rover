#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "motor_control.h"
#include "ultrasonic.h"
#include "metal_detector.h"

#define SAFE_DISTANCE_CM 13.0f

#define METAL_ALERT_STOP_MS 1500
#define METAL_REVERSE_MS 16200
#define METAL_TURN_MS 21600
#define METAL_MEMORY_MS 15000ULL 

#define SONAR_CYCLE_MS 60
#define LOG_CYCLE_MS 250
#define NAV_QUEUE_LEN 16

typedef enum {
    NAV_EVT_SONAR_READY = 0,
    NAV_EVT_METAL_STATE,
    NAV_EVT_MANEUVER_TIMEOUT
} nav_event_type_t;

typedef struct {
    nav_event_type_t type;
    union {
        float distances[4];
        metal_event_t metal;
    };
} nav_event_t;

typedef enum {
    STATE_FORWARD = 0,
    STATE_METAL_ALERT,
    STATE_METAL_REVERSE,
    STATE_METAL_TURN,
    STATE_OBSTACLE_TURN
} rover_state_t;

typedef enum {
    TURN_DIR_NONE = 0,
    TURN_DIR_LEFT,
    TURN_DIR_RIGHT
} turn_dir_t;


static QueueHandle_t nav_queue = NULL;
static QueueHandle_t metal_raw_queue = NULL;
static esp_timer_handle_t maneuver_timer = NULL;

static rover_state_t current_state = STATE_FORWARD;
static float latest_distances[4] = {400.0f, 400.0f, 400.0f, 400.0f};

static turn_dir_t last_metal_turn_dir = TURN_DIR_NONE;
static uint64_t last_metal_clear_ms = 0;
static uint8_t consecutive_metal_hits = 0;

static void maneuver_timer_cb(void *arg)
{
    (void)arg;
    nav_event_t evt = {
        .type = NAV_EVT_MANEUVER_TIMEOUT
    };
    xQueueSend(nav_queue, &evt, 0);
}

static void start_maneuver_timer(uint32_t duration_ms)
{
    esp_timer_stop(maneuver_timer);
    esp_timer_start_once(maneuver_timer, (uint64_t)duration_ms * 1000ULL);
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
    uint32_t tick_count = 0;

    while (1) {
        ultrasonic_trigger();
        vTaskDelay(pdMS_TO_TICKS(SONAR_CYCLE_MS));

        nav_event_t evt = {
            .type = NAV_EVT_SONAR_READY
        };
        read_distances(evt.distances);
        xQueueSend(nav_queue, &evt, 0);

        tick_count++;
        if ((tick_count * SONAR_CYCLE_MS) >= LOG_CYCLE_MS) {
            tick_count = 0;
            printf("[ST:%d] S1:%.1f S2:%.1f S3:%.1f S4:%.1f | MD_DIFF:%d\n",
                   current_state,
                   evt.distances[0], evt.distances[1], evt.distances[2], evt.distances[3],
                   metal_detector_get_difference());
            fflush(stdout);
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
    printf(">>> METAL DETECTED! (DIFF: %d) Alert 1.5s...\n", diff);
    fflush(stdout);
    stop_rover();
    current_state = STATE_METAL_ALERT;
    start_maneuver_timer(METAL_ALERT_STOP_MS);
}

static void navigation_task(void *pvParameters)
{
    (void)pvParameters;
    nav_event_t evt;

    printf("System initialized. Moving forward\n");
    fflush(stdout);
    current_state = STATE_FORWARD;
    forward();

    while (1) {
        if (xQueueReceive(nav_queue, &evt, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        if (evt.type == NAV_EVT_SONAR_READY) {
            for (int i = 0; i < 4; i++) {
                latest_distances[i] = evt.distances[i];
            }
        }

        switch (current_state) {
            case STATE_FORWARD:
                if (evt.type == NAV_EVT_METAL_STATE && evt.metal.detected) {
                    enter_metal_alert(evt.metal.difference);
                } else if (evt.type == NAV_EVT_SONAR_READY && any_obstacle(latest_distances)) {
                    float left_min = (latest_distances[0] < latest_distances[1]) ? latest_distances[0] : latest_distances[1];
                    float right_min = (latest_distances[2] < latest_distances[3]) ? latest_distances[2] : latest_distances[3];

                    if (left_min < right_min) {
                        printf(">>> Obstacle on the LEFT! Turning RIGHT...\n");
                        turn_right();
                    } else {
                        printf(">>> Obstacle on the RIGHT! Turning LEFT...\n");
                        turn_left();
                    }
                    fflush(stdout);
                    current_state = STATE_OBSTACLE_TURN;
                }
                break;

            case STATE_METAL_ALERT:
                if (evt.type == NAV_EVT_MANEUVER_TIMEOUT) {
                    printf(">>> Reversing (~20 cm)...\n");
                    fflush(stdout);
                    backward();
                    current_state = STATE_METAL_REVERSE;
                    start_maneuver_timer(METAL_REVERSE_MS);
                }
                break;

            case STATE_METAL_REVERSE:
                if (evt.type == NAV_EVT_MANEUVER_TIMEOUT) {
                    uint64_t now_ms = esp_timer_get_time() / 1000ULL;
                    bool same_object = (last_metal_turn_dir != TURN_DIR_NONE) &&
                                       ((now_ms - last_metal_clear_ms) < METAL_MEMORY_MS);

                    turn_dir_t chosen_dir;

                    if (same_object) {
                        chosen_dir = last_metal_turn_dir;
                        consecutive_metal_hits++;
                        printf(">>> Same metal zone (hit #%u): keeping direction %s\n",
                               consecutive_metal_hits,
                               (chosen_dir == TURN_DIR_RIGHT) ? "RIGHT" : "LEFT");
                    } else {
                        float left_min = (latest_distances[0] < latest_distances[1]) ? latest_distances[0] : latest_distances[1];
                        float right_min = (latest_distances[2] < latest_distances[3]) ? latest_distances[2] : latest_distances[3];

                        chosen_dir = (left_min < right_min) ? TURN_DIR_RIGHT : TURN_DIR_LEFT;
                        last_metal_turn_dir = chosen_dir;
                        consecutive_metal_hits = 1;
                        printf(">>> New metal zone: turning %s (L:%.1f R:%.1f)\n",
                               (chosen_dir == TURN_DIR_RIGHT) ? "RIGHT" : "LEFT",
                               left_min, right_min);
                    }
                    fflush(stdout);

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
                if (evt.type == NAV_EVT_MANEUVER_TIMEOUT) {
                    last_metal_clear_ms = esp_timer_get_time() / 1000ULL;
                    printf(">>> Maneuver complete. Moving forward.\n");
                    fflush(stdout);
                    forward();
                    current_state = STATE_FORWARD;
                }
                break;

            case STATE_OBSTACLE_TURN:
                if (evt.type == NAV_EVT_METAL_STATE && evt.metal.detected) {
                    enter_metal_alert(evt.metal.difference);
                } else if (evt.type == NAV_EVT_SONAR_READY && !any_obstacle(latest_distances)) {
                    printf(">>> Path is clear. Resuming forward motion.\n");
                    fflush(stdout);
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

    esp_timer_create_args_t timer_args = {
        .callback = maneuver_timer_cb,
        .name = "maneuver_timer"
    };
    esp_timer_create(&timer_args, &maneuver_timer);

    init_motor_system();
    init_ultrasonic_sensors();
    metal_detector_init();

    metal_detector_start(metal_raw_queue);

    xTaskCreate(sonar_task, "sonar_task", 3072, NULL, 2, NULL);
    xTaskCreate(metal_bridge_task, "metal_bridge", 2048, NULL, 3, NULL);
    xTaskCreate(navigation_task, "nav_fsm", 4096, NULL, 4, NULL);
}