#ifndef TECHO_BOARD_H
#define TECHO_BOARD_H
#ifdef __cplusplus
extern "C" {
#endif
#include "tuning.h"
void techo_start(void);
int64_t uptime_ms(void);
uint32_t board_random(void);
int board_free_heap(void);
uint64_t board_device_id(void);  /* The nRF52840 factory ID, unique per chip. */
bool board_button(void);
bool board_touch(void);
void board_begin(void);
void board_bootloader(void);
void board_sleep(void);
/* On battery, level is the number of filled bars. */
enum { BATTERY_USB=-2, BATTERY_UNKNOWN=-1, BATTERY_BARS=4 };
typedef struct { unsigned mv; int level; } Battery;
void board_read_battery(Battery *battery, int64_t now);
bool board_paint(Screen s, CardView card, const ScopeView *scope, int battery, bool clean);
bool board_sleep_picture(void);
void board_paper_status(void);
int board_getchar(void);
void board_print(const char *text);
bool journal_begin(uint32_t *dial);
bool journal_format(uint32_t *dial);
bool journal_dial(uint32_t hz);
bool journal_save(const Result *r, uint32_t boot, unsigned tests);
bool journal_clear(void);
bool journal_dump(void);
void journal_report(bool mounted);
/* Bluetooth LE (Nordic UART Service). ble_state: 0 off, 1 advertising, 2 connected. */
void ble_begin(void);
int ble_state(void);
void ble_print(const char *text);
int ble_getchar(void);
#ifdef __cplusplus
}
#endif
#endif
