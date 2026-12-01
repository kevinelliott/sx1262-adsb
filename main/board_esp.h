#ifndef LILYGO_BOARD_ESP_H
#define LILYGO_BOARD_ESP_H
/* ESP32-S3 boards with an SX1262 and a 128x64 SSD1306. Select one at build
 * time with idf.py -DBOARD=<name> (see the top-level CMakeLists.txt). */
#if defined(BOARD_HELTEC_V3)
/* Heltec WiFi LoRa 32 V3 / V3.1 / V3.2. The OLED shares the Vext switch
 * (active low) and has its own reset line. 1.8 V TCXO on DIO3. */
#define BOARD_NAME "Heltec V3"
enum { RF_CS=8, RF_CLK=9, RF_MOSI=10, RF_MISO=11, RF_RESET=12, RF_BUSY=13,
       OLED_SDA=17, OLED_SCL=18, OLED_RESET=21, VEXT=36, RF_TCXO=2 };
#else
/* LilyGO T3-S3 SX1262. 1.7 V TCXO on DIO3. */
#define BOARD_NAME "T3-S3"
enum { RF_CS=7, RF_CLK=5, RF_MOSI=6, RF_MISO=3, RF_RESET=8, RF_BUSY=34,
       OLED_SDA=18, OLED_SCL=17, OLED_RESET=-1, VEXT=-1, RF_TCXO=1 };
#endif
#endif
