#include "file_logger.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <time.h>
#include <sys/stat.h>
#include <stdio.h>
#include <stdlib.h>
#include "sdkconfig.h"

static const char *TAG = "FILE_LOGGER";
static bool s_spiffs_mounted = false;

// ===== ИНИЦИАЛИЗАЦИЯ SPIFFS =====
void file_logger_init(void) {
    if (s_spiffs_mounted) {
        ESP_LOGI(TAG, "SPIFFS already mounted, skipping");
        return;
    }
    ESP_LOGI(TAG, "Initializing SPIFFS");
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = NULL,
        .max_files = 5,
        .format_if_mount_failed = true
    };
    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount SPIFFS (%s)", esp_err_to_name(ret));
        return;
    }
    s_spiffs_mounted = true;
    size_t total = 0, used = 0;
    ret = esp_spiffs_info(NULL, &total, &used);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "SPIFFS mounted. Total: %d, Used: %d", total, used);
    }
}

// ===== ПРОВЕРКА СУЩЕСТВОВАНИЯ ФАЙЛА =====
bool file_logger_is_today_file_exists(const char *device_name) {
    time_t now = time(NULL);
    struct tm tm_info;
    localtime_r(&now, &tm_info);
    char filename[64];
    snprintf(filename, sizeof(filename), "/spiffs/%s_%d_%d_%d.txt",
             device_name, tm_info.tm_mday, tm_info.tm_mon + 1, tm_info.tm_year + 1900);
    struct stat st;
    return (stat(filename, &st) == 0);
}

// ===== ВСПОМОГАТЕЛЬНАЯ ФУНКЦИЯ ЗАПИСИ В ФАЙЛ =====
static void append_to_file(const char *device_name, const char *line) {
    if (!line) return;
    time_t now = time(NULL);
    struct tm tm_info;
    localtime_r(&now, &tm_info);
    char filename[64];
    snprintf(filename, sizeof(filename), "/spiffs/%s_%d_%d_%d.txt",
             device_name, tm_info.tm_mday, tm_info.tm_mon + 1, tm_info.tm_year + 1900);

    FILE *f = fopen(filename, "a");
    if (f) {
        fprintf(f, "%s\n", line);
        fclose(f);
        ESP_LOGD(TAG, "Appended to %s", filename);
    } else {
        ESP_LOGE(TAG, "Failed to open %s for append", filename);
    }
}

// ===== ДОБАВЛЕНИЕ ДАННЫХ (влажность и температура) =====
// Формат строки: device_name;время;влажность;температура;насос;клапан
void file_logger_append_data(const char *device_name, float temperature, int moisture_percent,
                             bool pump_state, bool valve_state) {
    time_t now = time(NULL);
    struct tm tm_info;
    localtime_r(&now, &tm_info);
    char time_str[20];
    strftime(time_str, sizeof(time_str), "%Y-%m-%d %H:%M:%S", &tm_info);
    char line[256];
    snprintf(line, sizeof(line), "%s;%s;%d;%.1f;%d;%d",
             device_name, time_str, moisture_percent, temperature,
             pump_state ? 1 : 0, valve_state ? 1 : 0);
    append_to_file(device_name, line);
    ESP_LOGD(TAG, "Data logged: %s", line);
}

// ===== ДОБАВЛЕНИЕ СОБЫТИЯ =====
// Формат: device_name;время;EVENT;компонент;состояние
void file_logger_log_event(const char *device_name, const char *component, const char *state) {
    time_t now = time(NULL);
    struct tm tm_info;
    localtime_r(&now, &tm_info);
    char time_str[20];
    strftime(time_str, sizeof(time_str), "%Y-%m-%d %H:%M:%S", &tm_info);
    char line[256];
    snprintf(line, sizeof(line), "%s;%s;EVENT;%s;%s",
             device_name, time_str, component, state);
    append_to_file(device_name, line);
    ESP_LOGD(TAG, "Event logged: %s", line);
}

// ===== ОСТАЛЬНЫЕ ФУНКЦИИ (ЗАГЛУШКИ) =====
void file_logger_update_chart_data(void) {}
void file_logger_update_chart_data_from_file(const char *filename) {}
void file_logger_get_chart_data(int32_t **temp, int32_t **humi, int *count) { *count = 0; }
void file_logger_get_pump_valve_data(int32_t **pump, int32_t **valve, int *count) { *count = 0; }
void file_logger_cleanup_old_logs(int days_threshold) {}