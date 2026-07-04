#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_sntp.h"
#include "time.h"
#include "command_server.h"
#include "wifi_app.h"
#include "sensors.h"
#include "motor_control.h"
#include "irrigation_logic.h"
#include "file_logger.h"
#include "time_manager.h"
#include "data_sender.h"
#include "button.h"
#include "log_stream.h"
#include "ota_recovery.h"
#include "sdkconfig.h"

static const char *TAG = "Main";

static void on_time_synced(void) {
    ESP_LOGI(TAG, "Time synchronized, initializing services...");
    time_manager_init();
    irrigation_logic_init();
    data_sender_init();
    ESP_LOGI(TAG, "All services initialized. System ready.");
}

void app_main(void) {
    ESP_LOGI(TAG, "Starting application");

    // Устанавливаем уровень логирования для всех модулей
    esp_log_level_set("*", ESP_LOG_INFO);

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    log_stream_init();

    if (ota_recovery_should_enter()) {
        ESP_LOGI(TAG, "Entering OTA recovery mode");
        ota_recovery_start_server(CONFIG_OTA_RECOVERY_PORT);
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        return;
    }

    wifi_network_init();

    sensors_init();
    motor_control_init();

    file_logger_init();

    command_server_start();
    wifi_init_sta();
    wifi_set_on_time_synced_callback(on_time_synced);
    button_init();

    ESP_LOGI(TAG, "System ready, waiting for NTP_SYNCED command...");

    // Основной цикл
    while (1) {
        sensor_data_t data = sensors_read();
        
        // Диагностика: выводим, что вызываем irrigation_logic_update
        ESP_LOGI(TAG, "Calling irrigation_logic_update");
        irrigation_logic_update(&data);
        
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}