#include "command_server.h"
#include "motor_control.h"
#include "irrigation_logic.h"
#include "sensors.h"
#include "data_sender.h"
#include "file_logger.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "cJSON.h"
#include "sdkconfig.h"
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <time.h>
#include <sys/stat.h>
#include "wifi_app.h"

static const char *TAG = "CMD_SERVER";

#define COMMAND_PORT 8889
#define BUFFER_SIZE 256

static int server_socket = -1;
static TaskHandle_t server_task_handle = NULL;

static char* handle_command(const char *cmd, int *out_len) {
    char *response = NULL;
    int response_len = 0;

    #define SET_RESPONSE(msg) do { \
        response = malloc(strlen(msg) + 1); \
        if (response) { strcpy(response, msg); response_len = strlen(response); } \
    } while(0)

    ESP_LOGI(TAG, "*** v2.2 *** handle_command: raw: %s", cmd);

    char cmd_clean[BUFFER_SIZE];
    strncpy(cmd_clean, cmd, BUFFER_SIZE - 1);
    cmd_clean[BUFFER_SIZE - 1] = '\0';
    size_t len = strlen(cmd_clean);
    while (len > 0 && (cmd_clean[len-1] == '\r' || cmd_clean[len-1] == '\n')) {
        cmd_clean[len-1] = '\0';
        len--;
    }

    if (cmd_clean[0] != '{') {
        ESP_LOGI(TAG, "Plain: %s", cmd_clean);

        if (strncmp(cmd_clean, "pump_speed:", 11) == 0) {
            int speed = atoi(cmd_clean + 11);
            if (speed >= 0 && speed <= 100) {
                motor_pump_set_speed(speed);
                irrigation_logic_set_pump_manual(true);
                char buf[64];
                snprintf(buf, sizeof(buf), "{\"status\":\"ok\",\"message\":\"Speed set to %d%%\"}", speed);
                SET_RESPONSE(buf);
            } else {
                SET_RESPONSE("{\"status\":\"error\",\"message\":\"Speed must be 0-100\"}");
            }
            if (out_len) *out_len = response_len;
            return response;
        }

        if (strcmp(cmd_clean, "valve_open") == 0) {
            irrigation_logic_set_valve_manual(true);
            irrigation_logic_set_valve_state(true);
            SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Valve opened\"}");
        }
        else if (strcmp(cmd_clean, "valve_close") == 0) {
            irrigation_logic_set_valve_manual(true);
            irrigation_logic_set_valve_state(false);
            SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Valve closed\"}");
        }
        else if (strcmp(cmd_clean, "pump_start") == 0 || strcmp(cmd_clean, "pump_on") == 0) {
            irrigation_logic_set_pump_manual(true);
            irrigation_logic_set_pump_state(true);
            SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Pump started\"}");
        }
        else if (strcmp(cmd_clean, "pump_stop") == 0 || strcmp(cmd_clean, "pump_off") == 0) {
            irrigation_logic_set_pump_manual(true);
            irrigation_logic_set_pump_state(false);
            SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Pump stopped\"}");
        }
        else if (strcmp(cmd_clean, "auto_mode") == 0) {
            irrigation_logic_set_auto_mode();
            SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Auto mode\"}");
        }
        else if (strcmp(cmd_clean, "send_data") == 0) {
            data_sender_request_data();
            SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Data sending enabled\"}");
        }
        else if (strcmp(cmd_clean, "stop_data") == 0) {
            data_sender_stop_data();
            SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Data sending disabled\"}");
        }
        else if (strcmp(cmd_clean, "NTP_SYNCED") == 0) {
            ESP_LOGI(TAG, "Received NTP_SYNCED from server, syncing time...");
            sync_time_with_server();
            SET_RESPONSE("OK");
        }
        else if (strcmp(cmd_clean, "status") == 0) {
            sensor_data_t data = sensors_read();
            char json_data[256];
            snprintf(json_data, sizeof(json_data),
                     "{\"moisture\":%d,\"temperature\":%.1f,\"level1\":%d,\"level2\":%d,\"pump\":\"%s\",\"valve\":\"%s\"}",
                     data.moisture_percent, data.temperature, data.level1, data.level2,
                     irrigation_logic_is_pump_active() ? "on" : "off",
                     irrigation_logic_is_valve_active() ? "on" : "off");
            char buf[512];
            snprintf(buf, sizeof(buf), "{\"status\":\"ok\",\"data\":%s}", json_data);
            SET_RESPONSE(buf);
        }
        // ===== read_log удалён (заменён на заглушку) =====
        else if (strcmp(cmd_clean, "read_log") == 0) {
            SET_RESPONSE("{\"status\":\"error\",\"message\":\"read_log disabled\"}");
        }
        else {
            ESP_LOGW(TAG, "Unknown plain: %s", cmd_clean);
            SET_RESPONSE("{\"status\":\"error\",\"message\":\"Unknown command\"}");
        }

        if (out_len) *out_len = response_len;
        return response;
    }

    // JSON-команды
    cJSON *root = cJSON_Parse(cmd_clean);
    if (root == NULL) {
        ESP_LOGE(TAG, "Invalid JSON");
        SET_RESPONSE("{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
        if (out_len) *out_len = response_len;
        return response;
    }

    cJSON *command = cJSON_GetObjectItem(root, "command");
    if (command == NULL) {
        ESP_LOGE(TAG, "No command field");
        SET_RESPONSE("{\"status\":\"error\",\"message\":\"Missing 'command'\"}");
        cJSON_Delete(root);
        if (out_len) *out_len = response_len;
        return response;
    }

    const char *cmd_str = command->valuestring;
    cJSON *params = cJSON_GetObjectItem(root, "params");
    ESP_LOGI(TAG, "JSON cmd: %s", cmd_str);

    if (strcmp(cmd_str, "pump_start") == 0 || strcmp(cmd_str, "pump_on") == 0) {
        irrigation_logic_set_pump_manual(true);
        irrigation_logic_set_pump_state(true);
        SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Pump started\"}");
    }
    else if (strcmp(cmd_str, "pump_stop") == 0 || strcmp(cmd_str, "pump_off") == 0) {
        irrigation_logic_set_pump_manual(true);
        irrigation_logic_set_pump_state(false);
        SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Pump stopped\"}");
    }
    else if (strcmp(cmd_str, "pump_speed") == 0) {
        if (params) {
            cJSON *speed = cJSON_GetObjectItem(params, "speed");
            if (speed && speed->type == cJSON_Number) {
                int s = (int)speed->valuedouble;
                motor_pump_set_speed(s);
                irrigation_logic_set_pump_manual(true);
                char buf[64];
                snprintf(buf, sizeof(buf), "{\"status\":\"ok\",\"message\":\"Speed set to %d%%\"}", s);
                SET_RESPONSE(buf);
            } else {
                SET_RESPONSE("{\"status\":\"error\",\"message\":\"Missing speed\"}");
            }
        } else {
            SET_RESPONSE("{\"status\":\"error\",\"message\":\"Missing params\"}");
        }
    }
    else if (strcmp(cmd_str, "valve_open") == 0) {
        irrigation_logic_set_valve_manual(true);
        irrigation_logic_set_valve_state(true);
        SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Valve opened\"}");
    }
    else if (strcmp(cmd_str, "valve_close") == 0) {
        irrigation_logic_set_valve_manual(true);
        irrigation_logic_set_valve_state(false);
        SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Valve closed\"}");
    }
    else if (strcmp(cmd_str, "auto_mode") == 0) {
        irrigation_logic_set_auto_mode();
        SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Auto mode\"}");
    }
    else if (strcmp(cmd_str, "send_data") == 0) {
        data_sender_request_data();
        SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Data sending enabled\"}");
    }
    else if (strcmp(cmd_str, "stop_data") == 0) {
        data_sender_stop_data();
        SET_RESPONSE("{\"status\":\"ok\",\"message\":\"Data sending disabled\"}");
    }
    else if (strcmp(cmd_str, "status") == 0) {
        sensor_data_t data = sensors_read();
        char json_data[256];
        snprintf(json_data, sizeof(json_data),
                 "{\"moisture\":%d,\"temperature\":%.1f,\"level1\":%d,\"level2\":%d,\"pump\":\"%s\",\"valve\":\"%s\"}",
                 data.moisture_percent, data.temperature, data.level1, data.level2,
                 irrigation_logic_is_pump_active() ? "on" : "off",
                 irrigation_logic_is_valve_active() ? "on" : "off");
        char buf[512];
        snprintf(buf, sizeof(buf), "{\"status\":\"ok\",\"data\":%s}", json_data);
        SET_RESPONSE(buf);
    }
    // ===== read_log в JSON удалён =====
    else if (strcmp(cmd_str, "read_log") == 0) {
        SET_RESPONSE("{\"status\":\"error\",\"message\":\"read_log disabled\"}");
    }
    else {
        ESP_LOGW(TAG, "Unknown JSON: %s", cmd_str);
        SET_RESPONSE("{\"status\":\"error\",\"message\":\"Unknown command\"}");
    }

    cJSON_Delete(root);
    if (out_len) *out_len = response_len;
    return response;
}

// ===== TCP-сервер команд =====
static void command_server_task(void *pvParameters) {
    ESP_LOGI(TAG, "Command server started on port %d", COMMAND_PORT);

    struct sockaddr_in server_addr;
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(COMMAND_PORT);
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);

    server_socket = socket(AF_INET, SOCK_STREAM, 0);
    if (server_socket < 0) {
        ESP_LOGE(TAG, "Unable to create socket");
        return;
    }

    int opt = 1;
    setsockopt(server_socket, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    if (bind(server_socket, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        ESP_LOGE(TAG, "Unable to bind socket");
        close(server_socket);
        return;
    }

    if (listen(server_socket, 5) < 0) {
        ESP_LOGE(TAG, "Unable to listen");
        close(server_socket);
        return;
    }

    ESP_LOGI(TAG, "Command server listening on port %d", COMMAND_PORT);

    while (1) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        int client_socket = accept(server_socket, (struct sockaddr *)&client_addr, &client_len);
        if (client_socket < 0) {
            ESP_LOGE(TAG, "Accept failed");
            continue;
        }

        char *rx_buffer = malloc(BUFFER_SIZE);
        if (!rx_buffer) {
            ESP_LOGE(TAG, "Failed to allocate rx buffer");
            close(client_socket);
            continue;
        }

        ssize_t len = recv(client_socket, rx_buffer, BUFFER_SIZE - 1, 0);
        if (len > 0) {
            rx_buffer[len] = '\0';
            ESP_LOGI(TAG, "Received: %s", rx_buffer);

            int resp_len = 0;
            char *response = handle_command(rx_buffer, &resp_len);
            if (response && resp_len > 0) {
                send(client_socket, response, resp_len, 0);
                free(response);
            } else {
                const char *err = "{\"status\":\"error\",\"message\":\"Internal error\"}";
                send(client_socket, err, strlen(err), 0);
            }
        } else {
            ESP_LOGW(TAG, "recv error or client closed");
        }

        free(rx_buffer);
        close(client_socket);
    }
}

void command_server_start(void) {
    if (server_task_handle != NULL) {
        ESP_LOGW(TAG, "Command server already running");
        return;
    }
    BaseType_t ret = xTaskCreate(command_server_task, "command_server", 8192, NULL, 5, &server_task_handle);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create command server task");
    }
}

void command_server_stop(void) {
    if (server_socket >= 0) {
        close(server_socket);
        server_socket = -1;
    }
    if (server_task_handle != NULL) {
        vTaskDelete(server_task_handle);
        server_task_handle = NULL;
    }
    ESP_LOGI(TAG, "Command server stopped");
}