#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"

/* Starts Wi-Fi in station mode, tuned for sustained uplink throughput, and
 * reconnects forever. Returns immediately; use wifi_link_wait() to block. */
void wifi_link_start(void);

/* Blocks until the station has an IP address or the timeout expires. */
bool wifi_link_wait(TickType_t timeout);

bool wifi_link_up(void);

/* RSSI of the current AP in dBm, or 0 when not connected. */
int8_t wifi_link_rssi(void);
