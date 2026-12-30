#include "stream.h"
#include <stdlib.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_psram.h"
#include "usb/usb_host.h"
#include "usb/uvc_host.h"

#define TAG "UVC"
#define MS() ((uint32_t)(esp_timer_get_time() / 1000))
static QueueHandle_t cams;
static atomic_bool requested;
void camera_start(void) { requested = true; }
static atomic_uint frames, bytes, errors, invalid, peak, gap, last;
static atomic_bool streaming;
static _Atomic(uvc_host_stream_hdl_t) handle;
static atomic_uint desired = 640;
static atomic_bool reconfigure;
void camera_mode(unsigned width) {
    if (width == 1280 || width == 640 || width == 320 || width == 160) {
        desired = width;
        reconfigure = true;
    }
}
static void mode_worker(void) {
    uvc_host_stream_hdl_t h = atomic_load(&handle);
    if (!h || !streaming || !atomic_exchange(&reconfigure, false))
        return;
    unsigned width = desired;
    uvc_host_stream_format_t f = {
        .h_res = width, .v_res = width * 9 / 16, .format = UVC_VS_FORMAT_MJPEG, .fps = 15};
    esp_err_t e = uvc_host_stream_format_select(h, &f);
    last = 0;
    ESP_LOGI(TAG, "CHANGE %u %s", width, esp_err_to_name(e));
}
static void host_worker(void *unused) {
    for (;;) {
        uint32_t flags = 0;
        esp_err_t e = usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "host %s", esp_err_to_name(e));
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}
static void found(const uvc_host_driver_event_data_t *e, void *user) {
    if (e->type == UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED && xQueueSend(cams, e, 0) != pdTRUE)
        errors++;
}
static bool jpeg_sof(const uvc_host_frame_t *f) {
    // Confirm the supplied dimensions from a real SOF marker, not only descriptors.
    const uint8_t *p = f->data;
    size_t n = f->data_len;
    for (size_t off = 2; off + 4 < n;) {
        if (p[off++] != 0xff)
            return false;
        while (off < n && p[off] == 0xff)
            off++;
        if (off + 3 > n)
            return false;
        uint8_t marker = p[off++];
        if (marker == 0xda || marker == 0xd9)
            return false;
        if (marker == 0x01 || (marker >= 0xd0 && marker <= 0xd8))
            continue;
        size_t len = (p[off] << 8) | p[off + 1];
        if (len < 2 || off + len > n)
            return false;
        if (marker == 0xc0 || marker == 0xc1 || marker == 0xc2) {
            if (len < 8)
                return false;
            unsigned h = (p[off + 3] << 8) | p[off + 4], w = (p[off + 5] << 8) | p[off + 6];
            return w == f->vs_format.h_res && h == f->vs_format.v_res;
        }
        off += len;
    }
    return false;
}
static bool frame(const uvc_host_frame_t *f, void *user) {
    int64_t received = esp_timer_get_time();
    unsigned n = f->data_len;
    if (n < 4 || n > f->data_buffer_len || f->data[0] != 0xff || f->data[1] != 0xd8) {
        invalid++;
        return true;
    }
    unsigned stop = n > 64 ? n - 64 : 1;
    bool end = false;
    for (unsigned p = n - 1; p >= stop; p--)
        if (f->data[p] == 0xd9 && f->data[p - 1] == 0xff) {
            end = true;
            break;
        }
    if (!end || !jpeg_sof(f)) {
        invalid++;
        return true;
    }
    uint32_t now = MS(), old = atomic_exchange(&last, now);
    if (old && now - old > gap)
        gap = now - old;
    frames++;
    bytes += n;
    if (n > peak)
        peak = n;
    stream_frame(f->data, n, received, frames);
    return true;
}
static void stream_evt(const uvc_host_stream_event_data_t *ev, void *ctx) {
    if (ev->type == UVC_HOST_DEVICE_DISCONNECTED) {
        atomic_store(&handle, NULL);
        streaming = false;
        last = 0;
        esp_err_t e = uvc_host_stream_close(ev->device_disconnected.stream_hdl);
        ESP_LOGW(TAG, "UVC_DETACH %s", esp_err_to_name(e));
    } else {
        unsigned k = ++errors;
        if (k <= 5 || (k % 1000) == 0)
            ESP_LOGW(TAG, "UVC_EVENT %d", (int)ev->type);
    }
}
static float pick_rate(const uvc_host_frame_info_t *f) {
    uint32_t iv = f->default_interval;
    if (f->interval_type) {
        uint32_t diff = UINT32_MAX;
        for (unsigned j = 0; j < f->interval_type && j < CONFIG_UVC_INTERVAL_ARRAY_SIZE; j++) {
            uint32_t v = f->interval[j];
            if (!v)
                continue;
            uint32_t delta = v > 666667 ? v - 666667 : 666667 - v;
            if (delta < diff) {
                diff = delta;
                iv = v;
            }
        }
    }
    return iv ? 10000000.0f / iv : 0;
}
static void try_cam(uvc_host_driver_event_data_t e) {
    if (streaming)
        return;
    uint8_t a = e.device_connected.dev_addr, idx = e.device_connected.uvc_stream_index;
    size_t n = e.device_connected.frame_info_num;
    if (!n || n > 256) {
        ESP_LOGE(TAG, "unsupported frame list %u", (unsigned)n);
        return;
    }
    uvc_host_frame_info_t *fs = calloc(n, sizeof(*fs));
    if (!fs)
        return;
    esp_err_t err = uvc_host_get_frame_list(a, idx, (uvc_host_frame_info_t(*)[])fs, &n);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "list %s", esp_err_to_name(err));
        free(fs);
        return;
    }
    for (unsigned i = 0; i < n; i++) {
        const uvc_host_frame_info_t *f = fs + i;
        ESP_LOGI(TAG, "MODE addr=%u stream=%u format=%s(%d) %ux%u default_iv=%lu selected_fps=%.3f",
                 a, idx, f->format == UVC_VS_FORMAT_MJPEG ? "MJPEG" : "OTHER", (int)f->format,
                 f->h_res, f->v_res, (unsigned long)f->default_interval, pick_rate(f));
    }
    if (!esp_psram_is_initialized()) {
        ESP_LOGE(TAG, "No PSRAM: descriptors only");
        free(fs);
        return;
    }
    for (int priority = 0; priority < 3 && !streaming; priority++)
        for (unsigned i = 0; i < n && !streaming; i++) {
            const uvc_host_frame_info_t *f = fs + i;
            if (f->format != UVC_VS_FORMAT_MJPEG || f->h_res > 1920 || f->v_res > 1080)
                continue;
            int rank = f->h_res == 1280 && f->v_res == 720
                           ? 0
                           : (f->h_res == 640 && f->v_res == 480 ? 1 : 2);
            if (rank != priority)
                continue;
            uvc_host_stream_config_t sc = {.frame_cb = frame,
                                           .event_cb = stream_evt,
                                           .usb = {.dev_addr = a, .uvc_stream_index = idx},
                                           .vs_format = {.h_res = f->h_res,
                                                         .v_res = f->v_res,
                                                         .fps = pick_rate(f),
                                                         .format = UVC_VS_FORMAT_MJPEG},
                                           .advanced = {.number_of_frame_buffers = 3,
                                                        .frame_size = 0,
                                                        .frame_heap_caps = MALLOC_CAP_SPIRAM,
                                                        .number_of_urbs = 4,
                                                        .urb_size = 28 * 1024}};
            uvc_host_stream_hdl_t h = NULL;
            err = uvc_host_stream_open(&sc, pdMS_TO_TICKS(2500), &h);
            if (err == ESP_OK) {
                streaming = true;
                last = 0;
                err = uvc_host_stream_start(h);
                if (err != ESP_OK) {
                    streaming = false;
                    uvc_host_stream_close(h);
                } else {
                    handle = h;
                    reconfigure = desired != f->h_res;
                }
            }
            ESP_LOGI(TAG, "START %ux%u requested_fps=%.3f %s", f->h_res, f->v_res, sc.vs_format.fps,
                     esp_err_to_name(err));
        }
    if (!streaming)
        ESP_LOGW(TAG, "No usable MJPEG mode; check mode list and buffers");
    free(fs);
}
static void capture_task(void *arg) {
    stream_init();
    while (!requested)
        vTaskDelay(pdMS_TO_TICKS(100));
    vTaskPrioritySet(NULL, 6);
    cams = xQueueCreate(8, sizeof(uvc_host_driver_event_data_t));
    if (!cams)
        abort();
    const usb_host_config_t hc = {.intr_flags = ESP_INTR_FLAG_LOWMED, .root_port_unpowered = true};
    ESP_ERROR_CHECK(usb_host_install(&hc));
    if (xTaskCreatePinnedToCore(host_worker, "usb", 5120, NULL, 12, NULL, 1) != pdPASS)
        abort();
    const uvc_host_driver_config_t dc = {.driver_task_stack_size = 7168,
                                         .driver_task_priority = 8,
                                         .xCoreID = 1,
                                         .create_background_task = true,
                                         .event_cb = found};
    ESP_ERROR_CHECK(uvc_host_install(&dc));
    vTaskDelay(pdMS_TO_TICKS(150));
    ESP_ERROR_CHECK(usb_host_lib_set_root_port_power(true));
    unsigned prev = 0, prevb = 0;
    uint32_t ts = MS();
    for (;;) {
        uvc_host_driver_event_data_t ev;
        if (xQueueReceive(cams, &ev, pdMS_TO_TICKS(250)) == pdTRUE)
            try_cam(ev);
        mode_worker();
        uint32_t now = MS(), dt = now - ts;
        if (dt < 2000)
            continue;
        uint32_t cnt = frames, b = bytes, t = last;
        ESP_LOGI(TAG,
                 "STAT ms=%lu active=%d good=%u fps=%.2f mbps=%.2f maxB=%u gap=%u age=%ld bad=%u "
                 "evt=%u freePS=%u",
                 (unsigned long)now, (int)streaming, (unsigned)cnt, (cnt - prev) * 1000.0 / dt,
                 (b - prevb) * .008 / dt, (unsigned)peak, (unsigned)gap,
                 t ? (long)(int32_t)(now - t) : -1L, (unsigned)invalid, (unsigned)errors,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        ts = now;
        prev = cnt;
        prevb = b;
    }
}
void app_main(void) {
    if (xTaskCreatePinnedToCore(capture_task, "camera", 8192, NULL, 6, NULL, 1) != pdPASS)
        abort();
}
