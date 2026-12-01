#ifndef LILYGO_NET_H
#define LILYGO_NET_H
/* Optional WiFi output for ESP32-S3 boards. Configure over USB:
 *   wifi ssid <name>       wifi pass <password>     wifi on | wifi off
 *   wifi push <ip>:<port>  (e.g. readsb --net-ri-port 30001; "wifi push off")
 * When connected, every "*<hex>;" line goes to TCP clients on port 30002
 * (readsb --net-connector=<board-ip>,30002,raw_in) and to the push target. */
#include <stdbool.h>
#include <stddef.h>

void net_start(void);                 /* Reads NVS. Starts WiFi if enabled. */
void net_publish(const char *line, size_t length);
bool net_command(const char *line);
void net_info(void);                  /* Prints the SXINFO line. */
const char *net_board(void);   /* Handles "wifi ..." console lines. */
/* Appends " wifi=<0 off|1 connecting|2 up> ip=<addr> clients=<n> push=<0|1>". */
void net_status(char *out, size_t capacity);
#endif
