/* WiFi station plus a tiny raw Mode S fan-out. The radio and field tasks
 * run on core 0, so the WiFi driver and lwIP are pinned to core 1 in
 * sdkconfig.defaults, where they only preempt the decoder for short bursts.
 * Publishing never blocks: a client that cannot keep up loses lines. */
#include "net.h"
#include "esp_event.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_app_desc.h"
#include "mdns.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { RAW_PORT = 30002, MAX_CLIENTS = 4 };
static char ssid[33], pass[65], push_host[40];
static unsigned push_port;
static bool enabled, started;
static atomic_int state;                 /* 0 off, 1 connecting, 2 up */
static atomic_bool push_up;
static esp_ip4_addr_t address;
static int clients[MAX_CLIENTS] = {-1,-1,-1,-1}, push_sock = -1;
static SemaphoreHandle_t lock;
static char hostname[20];
static bool mdns_up;

const char *net_board(void) {
#ifdef BOARD_HELTEC_V3
    return "heltec_v3";
#else
    return "t3s3";
#endif
}

/* Apps and Airwaves OS find boards by browsing _adsb-raw._tcp. */
static void advertise(void) {
    if (mdns_up) return;
    if (mdns_init()!=ESP_OK) return;
    mdns_hostname_set(hostname);
    mdns_instance_name_set(hostname);
    mdns_txt_item_t txt[]={
        {"board",net_board()},
        {"version",esp_app_get_description()->version},
        {"format","avr"},
    };
    mdns_service_add(NULL,"_adsb-raw","_tcp",RAW_PORT,txt,sizeof(txt)/sizeof(txt[0]));
    mdns_up=true;
}

static void load(void) {
    nvs_handle_t h;
    if (nvs_open("wifi",NVS_READONLY,&h)!=ESP_OK) return;
    size_t n=sizeof(ssid); nvs_get_str(h,"ssid",ssid,&n);
    n=sizeof(pass); nvs_get_str(h,"pass",pass,&n);
    n=sizeof(push_host); nvs_get_str(h,"push",push_host,&n);
    uint8_t on=0; nvs_get_u8(h,"on",&on); enabled=on;
    uint32_t port=0; nvs_get_u32(h,"push_port",&port); push_port=port;
    nvs_close(h);
}

static bool save(void) {
    nvs_handle_t h;
    if (nvs_open("wifi",NVS_READWRITE,&h)!=ESP_OK) return false;
    esp_err_t err=nvs_set_str(h,"ssid",ssid);
    if (!err) err=nvs_set_str(h,"pass",pass);
    if (!err) err=nvs_set_str(h,"push",push_host);
    if (!err) err=nvs_set_u32(h,"push_port",push_port);
    if (!err) err=nvs_set_u8(h,"on",enabled);
    if (!err) err=nvs_commit(h);
    nvs_close(h);
    return err==ESP_OK;
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg;
    if (base==WIFI_EVENT && id==WIFI_EVENT_STA_START) {
        atomic_store(&state,1); esp_wifi_connect();
    } else if (base==WIFI_EVENT && id==WIFI_EVENT_STA_DISCONNECTED) {
        atomic_store(&state,enabled?1:0);
        if (enabled) esp_wifi_connect();
    } else if (base==IP_EVENT && id==IP_EVENT_STA_GOT_IP) {
        address=((ip_event_got_ip_t *)data)->ip_info.ip;
        atomic_store(&state,2);
        advertise();
    }
}

static void drop(int *sock) {
    if (*sock>=0) { close(*sock); *sock=-1; }
}

static void send_all(int *sock, const char *line, size_t length) {
    if (*sock<0) return;
    int sent=send(*sock,line,length,MSG_DONTWAIT);
    /* A full buffer skips the frame. A partial send would leave half a line
     * that the next frame runs into, so close that client: readsb reconnects. */
    if (sent<0 ? errno!=EAGAIN && errno!=EWOULDBLOCK : (size_t)sent<length) drop(sock);
}

void net_publish(const char *line, size_t length) {
    if (!started || atomic_load(&state)!=2) return;
    xSemaphoreTake(lock,portMAX_DELAY);
    for (int i=0; i<MAX_CLIENTS; i++) send_all(&clients[i],line,length);
    send_all(&push_sock,line,length);
    atomic_store(&push_up,push_sock>=0);
    xSemaphoreGive(lock);
}

static void server_task(void *arg) {
    (void)arg;
    int listener=-1;
    int64_t next_push=0;
    for (;;) {
        if (atomic_load(&state)!=2) {
            drop(&listener);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        if (listener<0) {
            listener=socket(AF_INET,SOCK_STREAM,IPPROTO_IP);
            struct sockaddr_in a={.sin_family=AF_INET,.sin_port=htons(RAW_PORT),.sin_addr.s_addr=htonl(INADDR_ANY)};
            int one=1;
            setsockopt(listener,SOL_SOCKET,SO_REUSEADDR,&one,sizeof(one));
            if (bind(listener,(struct sockaddr *)&a,sizeof(a)) || listen(listener,2)) { drop(&listener); vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
            fcntl(listener,F_SETFL,O_NONBLOCK);
        }
        int fd=accept(listener,NULL,NULL);
        if (fd>=0) {
            xSemaphoreTake(lock,portMAX_DELAY);
            int slot=-1;
            for (int i=0; i<MAX_CLIENTS; i++) if (clients[i]<0) { slot=i; break; }
            if (slot<0) close(fd); else clients[slot]=fd;
            xSemaphoreGive(lock);
        }
        /* Keep one outgoing connection to readsb's raw input, if configured. */
        int64_t now=xTaskGetTickCount()*portTICK_PERIOD_MS;
        if (push_host[0] && push_port && push_sock<0 && now>=next_push) {
            next_push=now+5000;
            int s=socket(AF_INET,SOCK_STREAM,IPPROTO_IP);
            struct sockaddr_in a={.sin_family=AF_INET,.sin_port=htons(push_port)};
            struct timeval tv={.tv_sec=2};
            setsockopt(s,SOL_SOCKET,SO_SNDTIMEO,&tv,sizeof(tv));
            if (s>=0 && inet_pton(AF_INET,push_host,&a.sin_addr)==1 && !connect(s,(struct sockaddr *)&a,sizeof(a))) {
                xSemaphoreTake(lock,portMAX_DELAY); push_sock=s; xSemaphoreGive(lock);
                atomic_store(&push_up,true);
            } else if (s>=0) close(s);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void start_wifi(void) {
    if (!started) {
        lock=xSemaphoreCreateMutex();
        if (!lock || esp_netif_init()!=ESP_OK) return;
        esp_err_t err=esp_event_loop_create_default();
        if (err!=ESP_OK && err!=ESP_ERR_INVALID_STATE) return;
        esp_netif_t *sta=esp_netif_create_default_wifi_sta();
        uint8_t mac[6];
        esp_read_mac(mac,ESP_MAC_WIFI_STA);
        snprintf(hostname,sizeof(hostname),"adsb-%02x%02x%02x",mac[3],mac[4],mac[5]);
        esp_netif_set_hostname(sta,hostname);
        wifi_init_config_t cfg=WIFI_INIT_CONFIG_DEFAULT();
        if (esp_wifi_init(&cfg)!=ESP_OK) return;
        esp_event_handler_register(WIFI_EVENT,ESP_EVENT_ANY_ID,on_event,NULL);
        esp_event_handler_register(IP_EVENT,IP_EVENT_STA_GOT_IP,on_event,NULL);
        esp_wifi_set_storage(WIFI_STORAGE_RAM);
        esp_wifi_set_mode(WIFI_MODE_STA);
        xTaskCreatePinnedToCore(server_task,"raw",4096,NULL,2,NULL,1);
        started=true;
    }
    wifi_config_t wc={0};
    /* The driver takes a 32-byte SSID and 64-byte password, NUL optional. */
    memcpy(wc.sta.ssid,ssid,strnlen(ssid,sizeof(wc.sta.ssid)));
    memcpy(wc.sta.password,pass,strnlen(pass,sizeof(wc.sta.password)));
    esp_wifi_set_config(WIFI_IF_STA,&wc);
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    if (esp_wifi_start()==ESP_ERR_WIFI_CONN) esp_wifi_connect();
    else { esp_wifi_disconnect(); esp_wifi_connect(); }
    atomic_store(&state,1);
}

void net_start(void) {
    load();
    if (enabled && ssid[0]) start_wifi();
}

static const char *after(const char *line, const char *word) {
    size_t n=strlen(word);
    return !strncmp(line,word,n) ? line+n : NULL;
}

/* "info": what the apps need to identify a board before flashing or setup. */
void net_info(void) {
    uint8_t mac[6];
    esp_read_mac(mac,ESP_MAC_WIFI_STA);
    printf("SXINFO board=%s version=%s id=%02x%02x%02x%02x%02x%02x chip=esp32s3 wifi=1 ble=0\n",
           net_board(),esp_app_get_description()->version,mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
}

bool net_command(const char *line) {
    const char *v;
    if (strcmp(line,"wifi") && !after(line,"wifi ")) return false;
    if ((v=after(line,"wifi ssid "))) { strlcpy(ssid,v,sizeof(ssid)); }
    else if ((v=after(line,"wifi pass "))) { strlcpy(pass,v,sizeof(pass)); }
    else if (!strcmp(line,"wifi push off")) {
        push_host[0]=0; push_port=0;
        if (started) {
            xSemaphoreTake(lock,portMAX_DELAY); drop(&push_sock); atomic_store(&push_up,false); xSemaphoreGive(lock);
        }
    }
    else if ((v=after(line,"wifi push "))) {
        const char *colon=strrchr(v,':');
        unsigned port=colon?strtoul(colon+1,NULL,10):30001;
        size_t n=colon?(size_t)(colon-v):strlen(v);
        if (n>=sizeof(push_host) || !port) { puts("SXWIFI ERROR push"); return true; }
        memcpy(push_host,v,n); push_host[n]=0; push_port=port;
        if (started) { xSemaphoreTake(lock,portMAX_DELAY); drop(&push_sock); xSemaphoreGive(lock); }
    }
    else if (!strcmp(line,"wifi on")) {
        if (!ssid[0]) { puts("SXWIFI ERROR no ssid"); return true; }
        enabled=true; start_wifi();
    } else if (!strcmp(line,"wifi off")) {
        enabled=false;
        if (started) esp_wifi_stop();
        atomic_store(&state,0);
    } else if (strcmp(line,"wifi")) { puts("SXWIFI ERROR unknown"); return true; }
    if (strcmp(line,"wifi") && !save()) { puts("SXWIFI ERROR save"); return true; }
    char status[96]; status[0]=0;
    net_status(status,sizeof(status));
    printf("SXWIFI ssid=%s%s\n",ssid[0]?ssid:"-",status);
    return true;
}

void net_status(char *out, size_t capacity) {
    size_t used=strlen(out);
    snprintf(out+used,capacity-used," wifi=%d ip=" IPSTR " clients=%d push=%d",
        atomic_load(&state),IP2STR(&address),
        (clients[0]>=0)+(clients[1]>=0)+(clients[2]>=0)+(clients[3]>=0),(int)atomic_load(&push_up));
}
