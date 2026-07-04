#ifndef WIFI_APP_H
#define WIFI_APP_H

#include <stdbool.h>

void wifi_network_init(void);
void wifi_init_sta(void);
bool wifi_is_connected(void);
int tcp_send_data(const char *json_str);

// Синхронизация времени – запускается по команде NTP_SYNCED или автоматически
void sync_time_with_server(void);

// Установка callback, вызываемого после успешной синхронизации
void wifi_set_on_time_synced_callback(void (*cb)(void));

extern bool g_time_synced;

#endif