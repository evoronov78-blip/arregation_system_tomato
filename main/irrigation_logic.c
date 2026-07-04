#include "irrigation_logic.h"
#include "motor_control.h"
#include "time_manager.h"
#include "data_sender.h"
#include "file_logger.h"
#include "sensors.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include <stdio.h>   // для printf

static const char *TAG = "Irrigation";

#define THRESHOLD           CONFIG_MOISTURE_THRESHOLD
#define START_HOUR          CONFIG_PUMP_START_HOUR
#define END_HOUR            CONFIG_PUMP_END_HOUR
#define STOP_DELAY          CONFIG_PUMP_STOP_DELAY_AFTER_NO_WATER
#define MAX_RUN_TIME        CONFIG_MAX_PUMP_RUN_TIME
#define VALVE_DELAY         CONFIG_VALVE_OPEN_DELAY_AFTER_PUMP_STOP
#define DEVICE_NAME         CONFIG_DEVICE_NAME
#define MANUAL_TIMEOUT_MINUTES 20

static bool pump_active = false;
static bool valve_active = false;
static TickType_t pump_stop_tick = 0;
static TickType_t pump_start_tick = 0;
static bool no_water_detected = false;
static TickType_t no_water_tick = 0;

static bool pump_manual_mode = false;
static bool valve_manual_mode = false;
static TickType_t last_manual_action_tick = 0;

static int prev_level1 = -1;
static int prev_level2 = -1;

static void update_manual_action_time(void) {
    last_manual_action_tick = xTaskGetTickCount();
}

// ===== ФУНКЦИИ РУЧНОГО УПРАВЛЕНИЯ =====
void irrigation_logic_set_pump_state(bool active) {
    ESP_LOGI(TAG, "set_pump_state: active=%d", active);
    pump_active = active;
    if (active) {
        pump_start_tick = xTaskGetTickCount();
        motor_pump_start();
        ESP_LOGI(TAG, "Pump started (manual)");
        file_logger_log_event(DEVICE_NAME, "pump", "on");
    } else {
        pump_stop_tick = xTaskGetTickCount();
        motor_pump_stop();
        ESP_LOGI(TAG, "Pump stopped (manual)");
        file_logger_log_event(DEVICE_NAME, "pump", "off");
    }
    data_sender_send_state_update();
    update_manual_action_time();
}

void irrigation_logic_set_valve_state(bool active) {
    ESP_LOGI(TAG, "set_valve_state: active=%d", active);

    if (active) {
        sensor_data_t current = sensors_read();
        if (current.level1 == 1) {
            ESP_LOGW(TAG, "Cannot open valve: upper level detected (level1=1) – Бак полный");
            data_sender_send_state_update();
            return;
        }
    }

    valve_active = active;
    if (active) {
        motor_valve_open();
        ESP_LOGI(TAG, "Valve opened (manual) – Заполнение емкости в ручном режиме");
        file_logger_log_event(DEVICE_NAME, "valve", "on");
    } else {
        motor_valve_close();
        ESP_LOGI(TAG, "Valve closed (manual)");
        file_logger_log_event(DEVICE_NAME, "valve", "off");
        pump_stop_tick = 0;
    }
    data_sender_send_state_update();
    update_manual_action_time();
}

bool irrigation_logic_is_pump_active(void) { return pump_active; }
bool irrigation_logic_is_valve_active(void) { return valve_active; }

void irrigation_logic_set_pump_manual(bool enable) {
    pump_manual_mode = enable;
    ESP_LOGI(TAG, "Pump manual mode: %s", enable ? "ENABLED" : "DISABLED");
    if (enable) update_manual_action_time();
}

void irrigation_logic_set_valve_manual(bool enable) {
    valve_manual_mode = enable;
    ESP_LOGI(TAG, "Valve manual mode: %s", enable ? "ENABLED" : "DISABLED");
    if (enable) update_manual_action_time();
}

void irrigation_logic_set_auto_mode(void) {
    pump_manual_mode = false;
    valve_manual_mode = false;
    ESP_LOGI(TAG, "Switched to AUTO mode for both pump and valve");
}

// ===== ИНИЦИАЛИЗАЦИЯ =====
void irrigation_logic_init(void) {
    motor_control_init();
    motor_pump_stop();
    motor_valve_close();
    ESP_LOGI(TAG, "Irrigation logic ready");
    sensor_data_t init = sensors_read();
    prev_level1 = init.level1;
    prev_level2 = init.level2;
    ESP_LOGI(TAG, "Initial levels: level1=%d, level2=%d", prev_level1, prev_level2);
    data_sender_send_state_update();
    update_manual_action_time();
}

// ===== ОСНОВНАЯ ЛОГИКА ОБНОВЛЕНИЯ (вызывается каждую секунду) =====
void irrigation_logic_update(const sensor_data_t *data) {
    // ГАРАНТИРОВАННЫЙ ВЫВОД – даже если ESP_LOGI не работает
    printf("=== irrigation_logic_update called ===\n");

    // Игнорируем переданный data, читаем датчики заново
    sensor_data_t current = sensors_read();

    // ДИАГНОСТИЧЕСКИЙ ЛОГ
    ESP_LOGI(TAG, "DIAG: level1=%d, level2=%d, valve_active=%d, pump_active=%d",
             current.level1, current.level2, valve_active, pump_active);
    printf("DIAG: level1=%d, level2=%d, valve_active=%d, pump_active=%d\n",
           current.level1, current.level2, valve_active, pump_active);

    int hour = get_current_hour();
    TickType_t now_tick = xTaskGetTickCount();

    // ---- Проверка таймаута ручного режима ----
    if (pump_manual_mode || valve_manual_mode) {
        if ((now_tick - last_manual_action_tick) >= pdMS_TO_TICKS(MANUAL_TIMEOUT_MINUTES * 60 * 1000)) {
            ESP_LOGI(TAG, "Manual mode timeout (%d min) – switching to AUTO", MANUAL_TIMEOUT_MINUTES);
            irrigation_logic_set_auto_mode();
        }
    }

    // ===== 1. ОТСЛЕЖИВАНИЕ ИЗМЕНЕНИЙ УРОВНЕЙ (для отправки JSON) =====
    if (current.level1 != prev_level1 || current.level2 != prev_level2) {
        ESP_LOGI(TAG, "Level changed: level1=%d, level2=%d (was %d,%d)",
                 current.level1, current.level2, prev_level1, prev_level2);
        prev_level1 = current.level1;
        prev_level2 = current.level2;
        data_sender_send_state_update();
        data_sender_check_events(current.level1, current.level2, pump_active, valve_active);
    }

    // ===== 2. ПРИНУДИТЕЛЬНОЕ ЗАКРЫТИЕ КЛАПАНА ПРИ ВЕРХНЕМ УРОВНЕ =====
    if (current.level1 == 1) {
        ESP_LOGI(TAG, "!!! CRITICAL: upper level detected (level1=1) – closing valve NOW !!!");
        printf("!!! CRITICAL: closing valve NOW !!!\n");
        motor_valve_close();
        valve_active = false;
        pump_stop_tick = 0;
        file_logger_log_event(DEVICE_NAME, "valve", "off (forced by upper level)");
        data_sender_send_state_update();
    }

    // ===== 3. УПРАВЛЕНИЕ НАСОСОМ =====
    float avg_moisture = data_sender_get_avg_moisture();
    bool has_avg = data_sender_has_avg_data();
    float moisture_to_use = has_avg ? avg_moisture : current.moisture_percent;
    if (!has_avg) {
        ESP_LOGW(TAG, "No average moisture yet, using instantaneous value: %.1f%%", moisture_to_use);
    }

    // ---- 3.1 Автоматический режим насоса ----
    if (!pump_manual_mode) {
        bool auto_start_condition = (hour >= START_HOUR && hour < END_HOUR) &&
                                    (current.level2 == 1) &&
                                    (moisture_to_use < THRESHOLD);

        if (!pump_active) {
            if (auto_start_condition) {
                motor_pump_start();
                pump_active = true;
                pump_start_tick = now_tick;
                ESP_LOGI(TAG, "Pump started automatically (avg moist=%.1f%%, hour=%d)", moisture_to_use, hour);
                file_logger_log_event(DEVICE_NAME, "pump", "on (auto)");
                data_sender_send_state_update();
            }
        } else {
            bool should_stop = false;
            const char *stop_reason = "";

            if (current.level2 == 0) {
                if (!no_water_detected) {
                    no_water_detected = true;
                    no_water_tick = now_tick;
                    ESP_LOGI(TAG, "No water detected, waiting %d seconds before stopping pump", STOP_DELAY);
                }
                if ((now_tick - no_water_tick) >= pdMS_TO_TICKS(STOP_DELAY * 1000)) {
                    should_stop = true;
                    stop_reason = "no water";
                }
            } else {
                no_water_detected = false;
            }

            if (!should_stop && (now_tick - pump_start_tick) >= pdMS_TO_TICKS(MAX_RUN_TIME * 60 * 1000)) {
                should_stop = true;
                stop_reason = "timeout";
            }

            if (should_stop) {
                motor_pump_stop();
                pump_active = false;
                pump_stop_tick = now_tick;
                ESP_LOGI(TAG, "Pump stopped automatically (reason: %s)", stop_reason);
                file_logger_log_event(DEVICE_NAME, "pump", "off (auto)");
                data_sender_send_state_update();
                no_water_detected = false;
            }
        }
    }

    // ---- 3.2 Ручной режим насоса ----
    else {
        if (pump_active) {
            bool should_stop = false;
            const char *stop_reason = "";

            if (current.level2 == 0) {
                if (!no_water_detected) {
                    no_water_detected = true;
                    no_water_tick = now_tick;
                    ESP_LOGI(TAG, "No water detected (manual mode), waiting %d seconds", STOP_DELAY);
                }
                if ((now_tick - no_water_tick) >= pdMS_TO_TICKS(STOP_DELAY * 1000)) {
                    should_stop = true;
                    stop_reason = "no water (manual)";
                }
            } else {
                no_water_detected = false;
            }

            if (!should_stop && (now_tick - pump_start_tick) >= pdMS_TO_TICKS(MAX_RUN_TIME * 60 * 1000)) {
                should_stop = true;
                stop_reason = "timeout (manual)";
            }

            if (should_stop) {
                motor_pump_stop();
                pump_active = false;
                pump_stop_tick = now_tick;
                ESP_LOGI(TAG, "Pump stopped in manual mode (reason: %s)", stop_reason);
                file_logger_log_event(DEVICE_NAME, "pump", "off (manual)");
                data_sender_send_state_update();
                no_water_detected = false;
            }
        }
    }

    // ===== 4. АВТОМАТИЧЕСКОЕ ОТКРЫТИЕ КЛАПАНА ПОСЛЕ ОСТАНОВКИ НАСОСА =====
    if (!pump_active && pump_stop_tick != 0 && !valve_active && !is_valve_open()) {
        if ((now_tick - pump_stop_tick) >= pdMS_TO_TICKS(VALVE_DELAY * 1000)) {
            if (current.level1 == 0) {
                motor_valve_open();
                valve_active = true;
                ESP_LOGI(TAG, "Valve opened automatically (after %d sec from pump stop)", VALVE_DELAY);
                file_logger_log_event(DEVICE_NAME, "valve", "on (auto)");
                data_sender_send_state_update();
            } else {
                ESP_LOGI(TAG, "Valve not opened (upper level detected) – Бак полный");
            }
        }
    }
}