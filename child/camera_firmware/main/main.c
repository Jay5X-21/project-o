/* main.c — opossum drone camera board (Seeed XIAO ESP32-S3 Sense).
 *
 * Camera-only firmware. It sends JPEG frames from the onboard camera to the
 * GCS over UDP at the sensor's frame rate (or the encoder's, see below), at
 * the best quality the Wi-Fi link can carry. Flight control stays on the
 * flight controller board.
 *
 *   OV2640/OV3660 (hardware JPEG) ──► PSRAM frame buffers ──► UDP chunks ──► GCS
 *   GC0308 (raw) ──► PSRAM ──► JPEG encoder task ──┘          camera_bridge (ROS 2)
 *
 * Why UDP and not micro-ROS: XRCE-DDS sends large messages as reliable
 * fragments with acknowledgement round trips, which caps throughput at a few
 * hundred KB/s and stalls the whole stream on a single lost fragment. Raw UDP
 * keeps going: a lost chunk costs one frame, and the next frame is ~40 ms away.
 *
 * Wire format: stream_proto.h. Settings: idf.py menuconfig → "Camera stream".
 */
#include <errno.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"

#include "camera.h"
#include "stream_proto.h"
#include "wifi_link.h"

static const char *TAG = "stream";

#define LED_PIN          GPIO_NUM_21   /* XIAO user LED, active low */
#define LED_ON           0
#define LED_OFF          1

#define WINDOW_US        1000000       /* stats and quality-control period */
#define STALL_ABORT_US   1000000       /* give up on a frame if the link stays full this long */

#ifdef CONFIG_CAM_ADAPTIVE_QUALITY
#define Q_BEST   CONFIG_CAM_JPEG_QUALITY_BEST
#define Q_WORST  CONFIG_CAM_JPEG_QUALITY_WORST
#endif

/* Per-window counters for logging and quality control. */
typedef struct {
    int64_t  start_us;
    uint32_t frames;     /* frames fully handed to Wi-Fi */
    uint32_t aborted;    /* frames abandoned part-way */
    uint32_t cam_fail;
    uint64_t bytes;
    int64_t  stall_us;   /* time spent waiting for a full Wi-Fi TX queue */
} window_t;

/* Sends one frame as chunk datagrams. When the Wi-Fi TX queue is full
 * (ENOMEM), waits 1 ms and retries; that wait is the congestion signal for
 * the quality controller. Returns false if the frame was abandoned. */
static bool send_frame(int sock, const camera_frame_t *fb, stream_hdr_t *hdr, int64_t *stall_us)
{
    const uint64_t capture_us = fb->capture_us;
    const uint16_t count = (uint16_t)((fb->len + STREAM_CHUNK_PAYLOAD - 1) / STREAM_CHUNK_PAYLOAD);

    hdr->frame_len   = fb->len;
    hdr->chunk_count = count;
    hdr->capture_us  = capture_us;

    struct iovec iov[2] = {
        { .iov_base = hdr, .iov_len = sizeof(*hdr) },
        { 0 },
    };
    struct msghdr msg = { .msg_iov = iov, .msg_iovlen = 2 };

    for (uint16_t i = 0; i < count; i++) {
        const size_t off = (size_t)i * STREAM_CHUNK_PAYLOAD;
        const size_t len = (fb->len - off < STREAM_CHUNK_PAYLOAD) ? fb->len - off
                                                                 : STREAM_CHUNK_PAYLOAD;
        hdr->chunk_index  = i;
        hdr->chunk_offset = (uint32_t)off;
        iov[1].iov_base   = (void *)(fb->buf + off);
        iov[1].iov_len    = len;

        int64_t stall_start = 0;
        for (;;) {
            const int64_t now = esp_timer_get_time();
            hdr->tx_delay_us = (uint32_t)(now - (int64_t)capture_us);
            if (sendmsg(sock, &msg, 0) >= 0) break;

            if (errno != ENOMEM && errno != ENOBUFS && errno != EAGAIN) {
                if (stall_start) *stall_us += now - stall_start;
                ESP_LOGD(TAG, "sendmsg: errno %d", errno);
                return false;
            }
            if (!stall_start) stall_start = now;
            if (now - stall_start > STALL_ABORT_US || !wifi_link_up()) {
                *stall_us += now - stall_start;
                return false;
            }
            vTaskDelay(1);   /* 1 ms at CONFIG_FREERTOS_HZ=1000 */
        }
        if (stall_start) *stall_us += esp_timer_get_time() - stall_start;
    }
    return true;
}

/* Once per window: coarser JPEG when the link drops frames, finer when it has
 * room. Steps down fast (+2) and up slowly (−1) so the level settles just
 * under the link's capacity instead of oscillating across it. */
static int adapt_quality(int q, float drop_ratio, float stall_ratio)
{
#ifdef CONFIG_CAM_ADAPTIVE_QUALITY
    int next = q;
    if (drop_ratio > 0.10f || stall_ratio > 0.20f) {
        next = q + 2;
    } else if (drop_ratio < 0.03f && stall_ratio < 0.05f) {
        next = q - 1;
    }
    if (next < Q_BEST)  next = Q_BEST;
    if (next > Q_WORST) next = Q_WORST;
    if (next != q) camera_set_quality(next);
    return next;
#else
    return q;
#endif
}

static int open_socket(void)
{
    struct sockaddr_in dest = {
        .sin_family = AF_INET,
        .sin_port   = htons(CONFIG_CAM_STREAM_PORT),
    };
    if (inet_pton(AF_INET, CONFIG_CAM_STREAM_DEST_IP, &dest.sin_addr) != 1) {
        ESP_LOGE(TAG, "invalid destination IP \"%s\" (menuconfig → Camera stream)",
                 CONFIG_CAM_STREAM_DEST_IP);
        return -1;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket: errno %d", errno);
        return -1;
    }
    /* Mark packets as video (DSCP CS5). WMM-aware hops can give them the
     * video access category; it does nothing where it's ignored. */
    int tos = 0xA0;
    setsockopt(sock, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));

    if (connect(sock, (struct sockaddr *)&dest, sizeof(dest)) != 0) {
        ESP_LOGE(TAG, "connect: errno %d", errno);
        close(sock);
        return -1;
    }
    return sock;
}

static void stream_task(void *arg)
{
    int sock = open_socket();
    if (sock < 0) {
        vTaskDelete(NULL);
        return;
    }

    stream_hdr_t hdr = {
        .magic     = STREAM_MAGIC,
        .version   = STREAM_VERSION,
        .device_id = CONFIG_CAM_DEVICE_ID,
        .flags     = camera_is_grayscale() ? STREAM_FLAG_GRAYSCALE : 0,
        .width     = (uint16_t)camera_width(),
        .height    = (uint16_t)camera_height(),
        .session   = (uint16_t)esp_random(),
    };

    int      quality = CONFIG_CAM_JPEG_QUALITY_START;
    uint32_t frame_id = 0;
    uint64_t last_capture_us = 0;
    uint32_t sensor_period_us = 0;   /* shortest gap seen between frames = sensor frame period */
    uint32_t encoded_at_start = camera_frames_encoded();
    window_t w = { .start_us = esp_timer_get_time() };

    ESP_LOGI(TAG, "streaming %dx%d to %s:%d as drone %d",
             camera_width(), camera_height(), CONFIG_CAM_STREAM_DEST_IP,
             CONFIG_CAM_STREAM_PORT, CONFIG_CAM_DEVICE_ID);

    for (;;) {
        if (!wifi_link_up()) {
            gpio_set_level(LED_PIN, LED_OFF);
            wifi_link_wait(portMAX_DELAY);
            hdr.rssi = wifi_link_rssi();
            last_capture_us = 0;
            encoded_at_start = camera_frames_encoded();
            w = (window_t){ .start_us = esp_timer_get_time() };
        }

        camera_frame_t fb;
        if (!camera_frame_get(&fb)) {
            w.cam_fail++;
            continue;
        }

        const uint64_t cap = fb.capture_us;
        if (last_capture_us && cap > last_capture_us) {
            const uint64_t gap = cap - last_capture_us;
            if (gap > 4000 && (sensor_period_us == 0 || gap < sensor_period_us)) {
                sensor_period_us = (uint32_t)gap;
            }
        }
        last_capture_us = cap;

        hdr.frame_id = frame_id++;
        hdr.quality  = (uint8_t)fb.quality;

        if (send_frame(sock, &fb, &hdr, &w.stall_us)) {
            w.frames++;
            w.bytes += fb.len;
        } else {
            w.aborted++;
        }
        camera_frame_return(&fb);

        if ((frame_id & 7) == 0) {
            gpio_set_level(LED_PIN, (frame_id & 8) ? LED_ON : LED_OFF);
        }

        const int64_t now = esp_timer_get_time();
        const int64_t span = now - w.start_us;
        if (span < WINDOW_US) continue;

        const float secs        = span / 1e6f;
        const float fps         = w.frames / secs;
        const float stall_ratio = (float)w.stall_us / span;
        /* Frames we could have sent: every sensor frame with hardware JPEG,
         * every encoded one with software JPEG. The encoder, not the link,
         * caps that rate, so measuring drops against the sensor would push
         * quality down for nothing. */
        const uint32_t encoded  = camera_frames_encoded();
        const float source_fps  = camera_soft_jpeg()
                                ? (encoded - encoded_at_start) / secs
                                : (sensor_period_us ? 1e6f / sensor_period_us : 0.0f);
        encoded_at_start = encoded;
        float drop_ratio = 0.0f;
        if (source_fps > 0.0f) {
            drop_ratio = 1.0f - fps / source_fps;
            if (drop_ratio < 0.0f) drop_ratio = 0.0f;
        }

        hdr.rssi = wifi_link_rssi();
        ESP_LOGI(TAG, "%4.1f/%4.1f fps | %5.2f Mbit/s | %3u KB/frame | q %2d | rssi %d | "
                      "stall %2d%% | aborted %u | cam fail %u",
                 fps, source_fps, w.bytes * 8 / secs / 1e6f,
                 (unsigned)(w.frames ? w.bytes / w.frames / 1024 : 0), quality, hdr.rssi,
                 (int)(stall_ratio * 100), (unsigned)w.aborted, (unsigned)w.cam_fail);

        quality = adapt_quality(quality, drop_ratio, stall_ratio);
        w = (window_t){ .start_us = now };
    }
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    const gpio_config_t led = {
        .pin_bit_mask = 1ULL << LED_PIN,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&led);
    gpio_set_level(LED_PIN, LED_OFF);

    if (camera_start() != ESP_OK) {
        /* A camera board without a camera has nothing to do; a clean reboot
         * also recovers from a sensor that came up in a bad state. */
        ESP_LOGE(TAG, "camera init failed, restarting in 1 s");
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_restart();
    }

    wifi_link_start();

    /* Core 1: Wi-Fi and lwIP run on core 0. */
    xTaskCreatePinnedToCore(stream_task, "stream", 6144, NULL, 5, NULL, 1);
}
