/* Bluetooth LE output. The nRF52840's SoftDevice (S140, already present for
 * the UF2 bootloader) runs the link, so the receiver only queues text. The
 * Nordic UART Service carries the same "*<hex>;" lines as USB, which phones,
 * Web Bluetooth and the Airframes apps read without pairing. USB console
 * commands (status, tune, trigger) also work over this link.
 *
 * Capturing happens inside the SX1262. A Bluetooth event only delays the next
 * SPI poll by a few hundred microseconds, so advertising stays slow (about
 * once a second) and the connection interval long to keep those short. */
#include <Arduino.h>
#include <bluefruit.h>
#include <InternalFileSystem.h>
#include "board.h"

/* Console commands are short: a 64-byte receive FIFO instead of 256. */
static BLEUart uart(64);
static BLEDis dis;
static bool started;

/* Phones and Macs agree a larger MTU on their own; ask too, for centrals that
 * wait to be asked. A whole "*<28 hex>;" line then fits in one notification. */
static void connected(uint16_t handle) {
    BLEConnection *link=Bluefruit.Connection(handle);
    if (link) link->requestMtuExchange(BLE_GATT_ATT_MTU_MAX);
}

void ble_begin(void) {
    Bluefruit.autoConnLed(false);
    /* The default link carries 20 bytes per notification with room for one
     * queued, and Bluefruit gives up after 100 ms waiting for a free slot.
     * At a 100-200 ms connection interval that cut every line after its first
     * 20 bytes. Allow 244-byte notifications and queue four. */
    Bluefruit.configPrphConn(BLE_GATT_ATT_MTU_MAX,BLE_GAP_EVENT_LENGTH_DEFAULT,4,BLE_GATTC_WRITE_CMD_TX_QUEUE_SIZE_DEFAULT);
    if (!Bluefruit.begin(1,0)) return;
    /* begin() creates /adafruit/bond_prph and bond_cntr for pairing keys.
     * Each littlefs directory takes two of the journal's seven 4 KiB blocks,
     * leaving it no room. The UART service needs no pairing, so remove them. */
    InternalFS.rmdir_r("/adafruit");
    Bluefruit.setTxPower(0);
    /* A stable name per board: the last four hex digits of its device ID. */
    char name[20];
    snprintf(name,sizeof(name),"ADSB-TEcho-%04X",(unsigned)(NRF_FICR->DEVICEID[0]&0xffff));
    Bluefruit.setName(name);
    Bluefruit.Periph.setConnInterval(80,160);   /* 100-200 ms in 1.25 ms units. */
    Bluefruit.Periph.setConnectCallback(connected);
    dis.setManufacturer("LilyGO");
    dis.setModel("T-Echo SX1262 ADS-B");
    dis.begin();
    uart.begin();
    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
    Bluefruit.Advertising.addTxPower();
    Bluefruit.Advertising.addService(uart);
    Bluefruit.ScanResponse.addName();
    Bluefruit.Advertising.restartOnDisconnect(true);
    Bluefruit.Advertising.setInterval(1600,1600); /* 1 s in 0.625 ms units. */
    Bluefruit.Advertising.setFastTimeout(0);
    Bluefruit.Advertising.start(0);
    started=true;
}

int ble_state(void) {
    if (!started) return 0;
    return Bluefruit.connected() ? 2 : 1;
}

void ble_print(const char *text) {
    if (!started || !Bluefruit.connected() || !uart.notifyEnabled()) return;
    /* One notification carries at most the characteristic's length (about
     * 244 bytes) and the rest is dropped, so send long status lines in parts. */
    size_t left=strlen(text);
    while (left) {
        size_t part=left<200 ? left : 200;
        if (!uart.write((const uint8_t *)text,part)) return;
        text+=part; left-=part;
    }
}

int ble_getchar(void) {
    return started && uart.available() ? uart.read() : -1;
}
