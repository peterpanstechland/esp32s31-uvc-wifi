#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <unistd.h>
#include "hal/usb_serial_jtag_ll.h"
#include <errno.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"
#include "stream.h"

#define TAG "LIVE"
#define MAX_JPEG (512 * 1024)
#define PORT 46171

// Little endian on ESP32-S31. Keep the header naturally aligned.
typedef struct {
    uint8_t magic[4];
    uint32_t seq, length, skipped;
    int64_t capture_us, send_us;
} header_t;
_Static_assert(sizeof(header_t) == 32, "PC header must match");
typedef struct {
    header_t h;
    uint8_t jpeg[MAX_JPEG];
} frame_t;
static QueueHandle_t pool, pending;
static atomic_bool sending, ready, want_sta;
static atomic_uint dropped, sent;
static bool initialized, net_initialized;
static char view_key[33];
static SemaphoreHandle_t key_lock;
static int64_t now(void) { return esp_timer_get_time(); }

void stream_frame(const uint8_t *p, size_t n, int64_t t, uint32_t seq) {
    if (!sending)
        return;
    if (n > MAX_JPEG) {
        dropped++;
        return;
    }
    frame_t *f, *older;
    if (xQueueReceive(pool, &f, 0) != pdTRUE) {
        dropped++;
        return;
    }
    f->h = (header_t){.magic = {'U', 'V', 'C', '1'},
                      .seq = seq,
                      .length = n,
                      .capture_us = t,
                      .skipped = dropped};
    memcpy(f->jpeg, p, n);
    if (xQueueReceive(pending, &older, 0) == pdTRUE) {
        dropped++;
        xQueueSend(pool, &older, 0);
    }
    if (xQueueSend(pending, &f, 0) != pdTRUE) {
        dropped++;
        xQueueSend(pool, &f, 0);
    }
}
static int endpoint(int type) {
    struct sockaddr_in a = {
        .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_ANY), .sin_port = htons(PORT)};
    int fd = socket(AF_INET, type, 0);
    if (fd < 0 || bind(fd, (struct sockaddr *)&a, sizeof(a)) < 0) {
        ESP_LOGE(TAG, "bind %d", errno);
        abort();
    }
    return fd;
}

static void video_task(void *arg) {
    int fd = endpoint(SOCK_STREAM);
    if (listen(fd, 1) < 0)
        abort();
    for (;;) {
        struct sockaddr_in peer;
        socklen_t plen = sizeof(peer);
        int s = accept(fd, (struct sockaddr *)&peer, &plen);
        if (s < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        struct timeval timeout = {.tv_sec = 2};
        int yes = 1;
        setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));

        char req[36];
        if (recv(s, req, sizeof req, MSG_WAITALL) != sizeof req || memcmp(req, "VIEW", 4)) {
            close(s);
            continue;
        }
        xSemaphoreTake(key_lock, portMAX_DELAY);
        bool valid = ready && !memcmp(req + 4, view_key, 32);
        xSemaphoreGive(key_lock);
        if (!valid) {
            close(s);
            continue;
        }
        camera_start();
        frame_t *f;
        while (xQueueReceive(pending, &f, 0) == pdTRUE)
            xQueueSend(pool, &f, 0);
        ESP_LOGI(TAG, "viewer on");
        sending = true;
        bool run = true;
        while (run && ready) {
            if (xQueueReceive(pending, &f, pdMS_TO_TICKS(1600)) != pdTRUE)
                break;
            f->h.send_us = now();
            size_t remain = sizeof(header_t) + f->h.length;
            uint8_t *src = (uint8_t *)f;
            while (remain) {

                // Let TCP apply backpressure. Retain at most one waiting frame.
                const size_t block = 16384;
                int w = send(s, src, remain > block ? block : remain, 0);

                if (w < 1) {
                    run = false;
                    break;
                }
                remain -= w;
                src += w;
            }
            xQueueSend(pool, &f, 0);
            if (run)
                sent++;
            // Normal frame cadence blocks on pending. Higher-priority USB tasks preempt this task.
        }
        sending = false;
        close(s);
        ESP_LOGI(TAG, "viewer off");
    }
}
static void radio_event(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ip = data;
        ready = want_sta;
        ESP_LOGI(TAG, "STA IP " IPSTR, IP2STR(&ip->ip_info.ip));
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ready = false;
        ESP_LOGI(TAG, "STA lost reason=%u", ((wifi_event_sta_disconnected_t *)data)->reason);
        if (want_sta)
            esp_wifi_connect();
    }
}

static void stop_radio(void) {
    want_sta = false;
    ready = false;
    if (initialized) {
        esp_wifi_stop();
        wifi_config_t empty = {0};
        esp_wifi_set_config(WIFI_IF_STA, &empty);
    }
    initialized = false;
    xSemaphoreTake(key_lock, portMAX_DELAY);
    memset(view_key, 0, sizeof view_key);
    xSemaphoreGive(key_lock);
}
static void setup_net(void) {
    if (net_initialized)
        return;
    esp_log_level_set("wifi", ESP_LOG_ERROR);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    if (!esp_netif_create_default_wifi_sta())
        abort();
    wifi_init_config_t wc = WIFI_INIT_CONFIG_DEFAULT();
    wc.nvs_enable = 0;
    ESP_ERROR_CHECK(esp_wifi_init(&wc));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, radio_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, radio_event, NULL));
    if (xTaskCreatePinnedToCore(video_task, "stream", 6144, NULL, 5, NULL, 1) != pdPASS)
        abort();
    net_initialized = true;
}
static int unhex(const char *h, uint8_t *dest, size_t size) {
    size_t n = strlen(h);
    if ((n & 1) || n / 2 > size || strspn(h, "0123456789abcdef") != n)
        return -1;
    for (size_t j = 0; j < n; j += 2) {
        char b[] = {h[j], h[j + 1], 0};
        dest[j / 2] = (uint8_t)strtoul(b, NULL, 16);
    }
    return (int)n / 2;
}
static void launch_sta(char *params) {
    char *save = NULL;
    char *token = strtok_r(params, " ", &save), *ssid = strtok_r(NULL, " ", &save),
         *pw = strtok_r(NULL, " ", &save);
    if (!token || !ssid || !pw || strlen(token) != 32 || strspn(token, "0123456789abcdef") != 32)
        return;
    wifi_config_t config = {.sta = {.threshold.authmode = WIFI_AUTH_WPA2_PSK,
                                    .pmf_cfg = {.capable = true, .required = false}}};
    if (unhex(ssid, config.sta.ssid, 32) < 1 || unhex(pw, config.sta.password, 63) < 8) {
        ESP_LOGW(TAG, "STA input invalid");
        return;
    }

    setup_net();
    stop_radio();
    xSemaphoreTake(key_lock, portMAX_DELAY);
    memcpy(view_key, token, 32);
    xSemaphoreGive(key_lock);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &config));
    memset(&config, 0, sizeof config);
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
    initialized = true;
    want_sta = true;
    ESP_LOGI(TAG, "STA joining");
    esp_wifi_connect();
}

static void session_task(void *arg) {
    char input[270] = {0};
    size_t n = 0;
    // Poll only OUT endpoint. Leave the existing IDF console in control of TX.
    int64_t prev = 0;
    for (;;) {
        char c;
        while (usb_serial_jtag_ll_read_rxfifo((uint8_t *)&c, 1) == 1) {
            if (c == '\n') {
                input[n] = '\0';
                if (n > 5 && !strncmp(input, "SIZE ", 5))
                    camera_mode(atoi(input + 5));
                if (n > 40 && !strncmp(input, "STA ", 4))
                    launch_sta(input + 4);
                if (n == 4 && !strcmp(input, "STOP") && initialized) {
                    stop_radio();
                    ESP_LOGI(TAG, "STOPPED");
                }
                memset(input, 0, sizeof input);
                n = 0;
            } else if (n < sizeof(input) - 1)
                input[n++] = c;
        }
        if (now() - prev > 2000000) {
            prev = now();
            const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

            ESP_LOGI(TAG, "READY sent=%u skipped=%u heap=%u low=%u", sent, dropped,
                     (unsigned)heap_caps_get_free_size(caps),
                     (unsigned)heap_caps_get_minimum_free_size(caps));
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}
void stream_init(void) {
    key_lock = xSemaphoreCreateMutex();
    if (!key_lock)
        abort();
    pool = xQueueCreate(3, sizeof(frame_t *));
    pending = xQueueCreate(1, sizeof(frame_t *));
    if (!pool || !pending)
        abort();
    for (int j = 0; j < 3; j++) {
        frame_t *f = heap_caps_malloc(sizeof(*f), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!f)
            abort();
        xQueueSend(pool, &f, 0);
    }
    if (xTaskCreatePinnedToCore(session_task, "session", 8192, NULL, 4, NULL, 1) != pdPASS)
        abort();
}
