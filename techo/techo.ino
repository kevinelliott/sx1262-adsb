/* Board libraries expose C++ APIs. The receiver tasks and decoder are C. */
#include <SPI.h>
#include <Adafruit_TinyUSB.h>
#include <InternalFileSystem.h>
#include <Adafruit_GFX.h>
#include "board.h"

#include <bluefruit.h>

/* Start the receiver tasks first so their memory is guaranteed, then the
 * Bluetooth stack with what remains. A failed ble_begin leaves ble=0. */
void setup() { board_begin(); techo_start(); ble_begin(); }
void loop() { delay(1000); }
