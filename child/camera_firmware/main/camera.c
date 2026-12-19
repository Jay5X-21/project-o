/* camera.c — XIAO ESP32-S3 Sense camera setup for low-blur JPEG streaming.
 *
 * OV2640 and OV3660 modules encode JPEG in hardware, so the ESP32 only moves
 * bytes and the CPU stays free for Wi-Fi. Three PSRAM frame buffers with
 * GRAB_LATEST let the sensor keep capturing while a frame is being sent; the
 * sender always gets the newest frame, so latency doesn't build up when the
 * link slows.
 *
 * Some modules carry a GC0308 instead, which has no JPEG encoder. It sends
 * raw YUV422 (or Y8 for grayscale), and an encoder task on core 1 turns the
 * newest frame into JPEG with esp_new_jpeg, which uses the S3's SIMD
 * instructions. Three output buffers sit between the encoder and the sender:
 * one being sent, one ready, one being encoded. A newer frame replaces a
 * ready one the sender hasn't taken yet, so here too the sender always gets
 * the newest frame. Encoding, not the sensor, then sets the frame rate.
 */
#include "camera.h"

#include <stdio.h>

#include "esp_heap_caps.h"
#include "esp_jpeg_common.h"
#include "esp_jpeg_enc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sensor.h"

static const char *TAG = "camera";

/* Seeed XIAO ESP32-S3 Sense camera connector (same map as child/firmware/main/boards.h) */
#define PIN_PWDN   -1
#define PIN_RESET  -1
#define PIN_XCLK   10
#define PIN_SIOD   40
#define PIN_SIOC   39
#define PIN_D7     48
#define PIN_D6     11
#define PIN_D5     12
#define PIN_D4     14
#define PIN_D3     16
#define PIN_D2     18
#define PIN_D1     17
#define PIN_D0     15
#define PIN_VSYNC  38
#define PIN_HREF   47
#define PIN_PCLK   13

#if   defined(CONFIG_CAM_FRAME_SIZE_QVGA)
#define FRAME_SIZE FRAMESIZE_QVGA
#elif defined(CONFIG_CAM_FRAME_SIZE_CIF)
#define FRAME_SIZE FRAMESIZE_CIF
#elif defined(CONFIG_CAM_FRAME_SIZE_HVGA)
#define FRAME_SIZE FRAMESIZE_HVGA
#elif defined(CONFIG_CAM_FRAME_SIZE_SVGA)
#define FRAME_SIZE FRAMESIZE_SVGA
#elif defined(CONFIG_CAM_FRAME_SIZE_XGA)
#define FRAME_SIZE FRAMESIZE_XGA
#elif defined(CONFIG_CAM_FRAME_SIZE_HD)
#define FRAME_SIZE FRAMESIZE_HD
#else
#define FRAME_SIZE FRAMESIZE_VGA
#endif

#if   defined(CONFIG_CAM_GAIN_CEILING_4X)
#define GAIN_CEILING_X 4
#elif defined(CONFIG_CAM_GAIN_CEILING_8X)
#define GAIN_CEILING_X 8
#elif defined(CONFIG_CAM_GAIN_CEILING_32X)
#define GAIN_CEILING_X 32
#elif defined(CONFIG_CAM_GAIN_CEILING_64X)
#define GAIN_CEILING_X 64
#else
#define GAIN_CEILING_X 16
#endif

/* Mains lights pulse at twice the mains frequency: one cycle every 8.33 ms
 * at 60 Hz, 10 ms at 50 Hz. */
#if   defined(CONFIG_CAM_FLICKER_60HZ)
#define FLICKER_US 8333
#elif defined(CONFIG_CAM_FLICKER_50HZ)
#define FLICKER_US 10000
#else
#define FLICKER_US 0
#endif

#ifdef CONFIG_CAM_VFLIP
#define WANT_VFLIP 1
#else
#define WANT_VFLIP 0
#endif
#ifdef CONFIG_CAM_HMIRROR
#define WANT_HMIRROR 1
#else
#define WANT_HMIRROR 0
#endif

static sensor_t   *s_sensor;
static framesize_t s_frame_size = FRAME_SIZE;   /* what the sensor runs at (GC0308: VGA at most) */
static bool        s_soft;                      /* the ESP32 encodes the JPEG */
static volatile int s_quality = CONFIG_CAM_JPEG_QUALITY_START;

static uint64_t fb_time_us(const camera_fb_t *fb)
{
    return (uint64_t)fb->timestamp.tv_sec * 1000000ULL + (uint64_t)fb->timestamp.tv_usec;
}

/* The OV2640 and OV3660 are tuned register by register below; anything else
 * runs on the driver's defaults with its own auto exposure. */
static bool is_ov(const sensor_t *s)
{
    return s->id.PID == OV2640_PID || s->id.PID == OV3660_PID;
}

static void set_gain_ceiling(sensor_t *s)
{
    if (s->id.PID == OV3660_PID) {
        /* The driver's set_gainceiling() writes the enum index (0..6) into
         * 0x3A18/0x3A19, which hold the ceiling in 1/16x steps, so it would
         * cap gain below 1x. Write the register directly instead. */
        int v = GAIN_CEILING_X * 16;
        if (v > 0x3FF) v = 0x3FF;
        s->set_reg(s, 0x3A18, 0xFFFF, v);
    } else {
        gainceiling_t g = GAINCEILING_16X;
        switch (GAIN_CEILING_X) {
            case 4:  g = GAINCEILING_4X;  break;
            case 8:  g = GAINCEILING_8X;  break;
            case 32: g = GAINCEILING_32X; break;
            case 64: g = GAINCEILING_64X; break;
            default: break;
        }
        s->set_gainceiling(s, g);
    }
}

#if !FLICKER_US
/* Daylight has no light flicker, so turn the sensor's banding filter off.
 * With it on (the driver's default on both sensors), auto exposure works in
 * whole flicker steps (8.3 ms at 60 Hz) and can't get short enough for
 * direct sun, which needs well under 1 ms: the image washes out. */
static void banding_filter_off(sensor_t *s)
{
    if (s->id.PID == OV3660_PID) {
        s->set_reg(s, 0x3A00, 0x20, 0);   /* AEC CTRL00 bit 5: band function */
    } else if (s->id.PID == OV2640_PID) {
        s->set_reg(s, 0x113, 0x20, 0);    /* COM8 (sensor bank) bit 5: banding filter */
    }
}
#endif

static void tune_sensor(sensor_t *s)
{
    const bool ov3660 = (s->id.PID == OV3660_PID);

    /* Orientation. The OV3660's native readout is vertically flipped compared
     * with the OV2640 on this module (Espressif's examples set vflip=1 on
     * OV3660 just to get an upright image), so invert the request for it. */
    s->set_vflip(s, ov3660 ? !WANT_VFLIP : WANT_VFLIP);
    s->set_hmirror(s, WANT_HMIRROR);

    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_lenc(s, 1);       /* lens shading correction */
    s->set_bpc(s, 1);        /* black pixel correction */
    s->set_wpc(s, 1);        /* white pixel correction */
    s->set_raw_gma(s, 1);
    s->set_dcw(s, 1);        /* downscaling, needed for sub-UXGA sizes on OV2640 */
    s->set_ae_level(s, 0);

    /* Night mode lets AEC stretch exposure across several frames: blur and a
     * lower frame rate. Keep it off in every mode. */
    s->set_aec2(s, 0);

#ifdef CONFIG_CAM_GRAYSCALE
    s->set_special_effect(s, 2);
#endif

#ifdef CONFIG_CAM_EXPOSURE_MOTION
    s->set_exposure_ctrl(s, 0);
#ifdef CONFIG_CAM_EXPOSURE_LINES
    s->set_aec_value(s, CONFIG_CAM_EXPOSURE_LINES);
#else
    s->set_aec_value(s, 64);   /* short placeholder; set_flicker() picks the real value */
#endif
#else
    s->set_exposure_ctrl(s, 1);
#endif
    s->set_gain_ctrl(s, 1);
    set_gain_ceiling(s);

#if !FLICKER_US
    banding_filter_off(s);
#endif
}

/* GC0308 and other sensors: orientation and the sensor's own auto exposure,
 * gain and white balance. Only call setters the driver implements; its
 * placeholders log "Unsupported". Grayscale needs nothing here: the sensor
 * was started in Y8 mode. */
static void tune_other_sensor(sensor_t *s)
{
    s->set_vflip(s, WANT_VFLIP);
    s->set_hmirror(s, WANT_HMIRROR);
    s->set_whitebal(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_gain_ctrl(s, 1);
#if defined(CONFIG_CAM_EXPOSURE_MOTION) || FLICKER_US
    ESP_LOGW(TAG, "fixed exposure, anti-flicker and gain ceiling are only implemented "
                  "for OV2640/OV3660: this sensor runs its own auto exposure");
#endif
}

/* Shortest gap between consecutive frames = the sensor's frame period.
 * Also flushes frames captured before the settings above took effect. */
static uint32_t measure_frame_period_us(int frames)
{
    uint64_t last = 0;
    uint32_t best = 0;
    for (int i = 0; i < frames; i++) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) continue;
        const uint64_t t = fb_time_us(fb);
        esp_camera_fb_return(fb);
        if (last && t > last && (best == 0 || t - last < best)) best = (uint32_t)(t - last);
        last = t;
    }
    return best;
}

#if FLICKER_US
#define EXTEND_LINES 200   /* frame lengthening used to time one sensor line */

/* Times one sensor line, the unit of the exposure and frame-length registers:
 * lengthens the frame by EXTEND_LINES, measures how much longer it takes,
 * then restores it. Needs no knowledge of the sensor's clocks. Returns 0 if
 * the frame length didn't change (unknown sensor or register). */
static float measure_line_us(sensor_t *s, uint32_t period_us)
{
    int reg, mask;
    if (s->id.PID == OV3660_PID) {
        reg = 0x380E; mask = 0xFFFF;            /* VTS: total lines per frame */
    } else if (s->id.PID == OV2640_PID) {
        reg = 0x146;  mask = 0xFF;              /* FLL: extra lines per frame (sensor bank) */
    } else {
        return 0;
    }
    const int orig = s->get_reg(s, reg, mask);
    if (orig < 0 || orig + EXTEND_LINES > mask) return 0;

    s->set_reg(s, reg, mask, orig + EXTEND_LINES);
    measure_frame_period_us(3);                 /* skip frames already under way */
    const uint32_t longer = measure_frame_period_us(6);
    s->set_reg(s, reg, mask, orig);
    measure_frame_period_us(3);

    if (longer <= period_us) return 0;
    return (float)(longer - period_us) / EXTEND_LINES;
}

/* Fallback when measuring fails: derive the line time from the registers. */
static float estimate_line_us(sensor_t *s, uint32_t period_us)
{
    if (s->id.PID == OV3660_PID) {
        const int vts = s->get_reg(s, 0x380E, 0xFFFF);
        return vts > 0 ? (float)period_us / vts : 0;
    }
    if (s->id.PID == OV2640_PID) {
        /* BD60 holds one 60 Hz cycle in lines for a 24 MHz XCLK. */
        const int bd60 = s->get_reg(s, 0x150, 0xFF);
        return bd60 > 0 ? 8333.0f * 24 / (bd60 * CONFIG_CAM_XCLK_MHZ) : 0;
    }
    return 0;
}

/* Rows are exposed one after another, so if the exposure doesn't span a
 * whole number of light-flicker cycles, rows get different amounts of light:
 * dark bands that roll through the image. This times the sensor's lines,
 * points the sensor's flicker filter (used by Auto exposure) at the right
 * frequency, and in Motion mode fixes the exposure at whole cycles. Using as
 * many cycles as fit in a frame also makes any timing error ~4x fainter. */
static void set_flicker(sensor_t *s, uint32_t period_us)
{
    const bool ov3660 = (s->id.PID == OV3660_PID);
    const bool is50 = (FLICKER_US == 10000);

    float line_us = period_us ? measure_line_us(s, period_us) : 0;
    const char *how = "measured";
    if (line_us <= 0 && period_us) {
        line_us = estimate_line_us(s, period_us);
        how = "estimated";
    }
    if (line_us <= 0) {
        ESP_LOGW(TAG, "anti-flicker: unknown timing for this sensor; "
                      "expect rolling bands under mains lights");
        return;
    }

    const int band60 = (int)(8333.0f / line_us + 0.5f);
    const int band50 = (int)(10000.0f / line_us + 0.5f);
    const int frame_lines = (int)(period_us / line_us);

    if (ov3660) {
        s->set_reg(s, 0x3C01, 0x80, 0x80);              /* band frequency set manually */
        s->set_reg(s, 0x3C00, 0x04, is50 ? 0x04 : 0);   /* 0 = 60 Hz, 1 = 50 Hz */
        s->set_reg(s, 0x3A0A, 0x3FF, band60);           /* 60 Hz band step (lines) */
        s->set_reg(s, 0x3A08, 0x3FF, band50);           /* 50 Hz band step (lines) */
        s->set_reg(s, 0x3A0D, 0x3F, frame_lines / band60);  /* max bands per frame */
        s->set_reg(s, 0x3A0E, 0x3F, frame_lines / band50);
    } else {
        s->set_reg(s, 0x10C, 0x06, is50 ? 0x04 : 0);    /* COM3: band frequency, no auto-detect */
        s->set_reg(s, 0x14E, 0xF0, ((band50 >> 8) & 3) << 6 | ((band60 >> 8) & 3) << 4);
        s->set_reg(s, 0x150, 0xFF, band60 & 0xFF);      /* BD60 */
        s->set_reg(s, 0x14F, 0xFF, band50 & 0xFF);      /* BD50 */
    }

#ifdef CONFIG_CAM_EXPOSURE_MOTION
    /* Leave a few lines spare so the exposure never stretches the frame. */
    const int fit = (int)((period_us - 8 * line_us) / FLICKER_US);
    int cycles = CONFIG_CAM_FLICKER_CYCLES;
    if (cycles == 0 || cycles > fit) cycles = fit;
    if (cycles < 1) cycles = 1;
    const int lines = (int)(cycles * FLICKER_US / line_us + 0.5f);
    s->set_aec_value(s, lines);
    ESP_LOGI(TAG, "anti-flicker %d Hz: line %.2f us (%s), exposure %d cycle%s = %.1f ms (%d lines)",
             is50 ? 50 : 60, line_us, how, cycles, cycles == 1 ? "" : "s",
             cycles * FLICKER_US / 1000.0f, lines);
#else
    ESP_LOGI(TAG, "anti-flicker %d Hz: line %.2f us (%s), sensor flicker filter set",
             is50 ? 50 : 60, line_us, how);
#endif
}
#endif

/* ---- Software JPEG (sensors without an encoder) ------------------------ */

#define SOFT_SLOTS 3

typedef struct {
    uint8_t *buf;
    size_t   cap;
    size_t   len;
    uint64_t capture_us;
    int      quality;
} soft_slot_t;

static soft_slot_t       s_slot[SOFT_SLOTS];
static int               s_ready = -1;     /* newest encoded frame, not yet taken */
static int               s_sending = -1;   /* frame the sender holds */
static portMUX_TYPE      s_slot_lock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_ready_sem;
static jpeg_enc_handle_t s_enc;
static volatile uint32_t s_encoded;

/* The stream's quality scale is the OV sensors' (lower = better, 4-63).
 * esp_new_jpeg takes libjpeg-style 1-100. Treat q as scaling the standard
 * quantisation tables by 3q % and invert libjpeg's scaling curve: q 10 gives
 * 85, q 12 gives 82, q 35 gives 47. */
static uint8_t encoder_quality(int q)
{
    const int scale = 3 * q;
    int Q = scale <= 100 ? (200 - scale) / 2 : 5000 / scale;
    if (Q < 1)   Q = 1;
    if (Q > 100) Q = 100;
    return (uint8_t)Q;
}

static size_t raw_frame_bytes(void)
{
    return (size_t)camera_width() * camera_height() * (camera_is_grayscale() ? 1 : 2);
}

static jpeg_error_t encode(const camera_fb_t *fb, soft_slot_t *slot)
{
    if (fb->len < raw_frame_bytes()) return JPEG_ERR_NO_MORE_DATA;   /* short frame */
    int out = 0;
    const jpeg_error_t e = jpeg_enc_process(s_enc, fb->buf, (int)raw_frame_bytes(),
                                            slot->buf, (int)slot->cap, &out);
    if (e == JPEG_ERR_OK && out <= 0) return JPEG_ERR_FAIL;
    slot->len = (size_t)out;
    slot->capture_us = fb_time_us(fb);
    return e;
}

#define TIMED_FRAMES 10   /* encodes timed at start-up for the log */

static void encode_task(void *arg)
{
    int applied_q = s_quality;
    uint32_t fails = 0;
    int timed = 0;
    int64_t best_us = 0;

    for (;;) {
        /* A free slot: at most two are taken (ready, sending), and only this
         * task fills them, so the one picked stays free until published. */
        int w = 0;
        taskENTER_CRITICAL(&s_slot_lock);
        while (w == s_ready || w == s_sending) w++;
        taskEXIT_CRITICAL(&s_slot_lock);

        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) continue;

        const int q = s_quality;
        if (q != applied_q) {
            jpeg_enc_set_quality(s_enc, encoder_quality(q));
            applied_q = q;
        }
        const size_t in_len = fb->len;
        const int64_t t0 = esp_timer_get_time();
        const jpeg_error_t e = encode(fb, &s_slot[w]);
        const int64_t dt = esp_timer_get_time() - t0;
        esp_camera_fb_return(fb);
        if (e != JPEG_ERR_OK) {
            if ((fails++ % 100) == 0) {
                ESP_LOGW(TAG, "JPEG encode failed (%d; frame %u bytes, expected %u), %u so far",
                         e, (unsigned)in_len, (unsigned)raw_frame_bytes(), (unsigned)fails);
            }
            continue;
        }
        s_slot[w].quality = q;

        /* Shows what the encoder can keep up with: it sets the frame rate. */
        if (timed < TIMED_FRAMES) {
            if (best_us == 0 || dt < best_us) best_us = dt;
            if (++timed == TIMED_FRAMES) {
                ESP_LOGI(TAG, "software JPEG (%s): %.1f ms per frame = %.1f fps max, %u KB at q %d",
                         camera_is_grayscale() ? "grayscale" : "YUV 4:2:0",
                         best_us / 1000.0, 1e6 / best_us,
                         (unsigned)(s_slot[w].len / 1024), q);
            }
        }

        taskENTER_CRITICAL(&s_slot_lock);
        s_ready = w;          /* replaces a ready frame the sender didn't take */
        s_encoded++;
        taskEXIT_CRITICAL(&s_slot_lock);
        xSemaphoreGive(s_ready_sem);

        /* The sensor always has a newer frame, so this loop would never
         * block: give core 1's idle task (and its watchdog) a tick. */
        vTaskDelay(1);
    }
}

static esp_err_t soft_jpeg_start(void)
{
    const bool gray = camera_is_grayscale();
    jpeg_enc_config_t ec = DEFAULT_JPEG_ENC_CONFIG();
    ec.width       = camera_width();
    ec.height      = camera_height();
    ec.src_type    = gray ? JPEG_PIXEL_FORMAT_GRAY : JPEG_PIXEL_FORMAT_YCbYCr;  /* GC0308: Y Cb Y Cr */
    ec.subsampling = gray ? JPEG_SUBSAMPLE_GRAY : JPEG_SUBSAMPLE_420;
    ec.quality     = encoder_quality(s_quality);
    /* One core. The encoder's two-core mode (Huffman coding in a helper task
     * on core 0) measured no faster on this board (74 ms per VGA frame
     * either way), and an encode started from core 0 hung in that mode. */
    ec.task_enable = false;

    const jpeg_error_t e = jpeg_enc_open(&ec, &s_enc);
    if (e != JPEG_ERR_OK) {
        ESP_LOGE(TAG, "jpeg_enc_open failed: %d", e);
        return ESP_FAIL;
    }

    /* One byte per pixel is far more than any JPEG of it at these qualities. */
    for (int i = 0; i < SOFT_SLOTS; i++) {
        s_slot[i].cap = (size_t)camera_width() * camera_height();
        s_slot[i].buf = heap_caps_aligned_calloc(16, 1, s_slot[i].cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_slot[i].buf) {
            ESP_LOGE(TAG, "no PSRAM for JPEG buffers");
            return ESP_ERR_NO_MEM;
        }
    }
    s_ready_sem = xSemaphoreCreateBinary();
    if (!s_ready_sem) return ESP_ERR_NO_MEM;

    /* Core 1, below the sender (priority 5): the sender runs whenever it has
     * something to do, and the encoder takes the rest of the core. */
    if (xTaskCreatePinnedToCore(encode_task, "jpeg_enc", 6144, NULL, 4, NULL, 1) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* ---- Start-up ----------------------------------------------------------- */

esp_err_t camera_start(void)
{
    camera_config_t cfg = {
        .pin_pwdn = PIN_PWDN, .pin_reset = PIN_RESET, .pin_xclk = PIN_XCLK,
        .pin_sccb_sda = PIN_SIOD, .pin_sccb_scl = PIN_SIOC,
        .pin_d7 = PIN_D7, .pin_d6 = PIN_D6, .pin_d5 = PIN_D5, .pin_d4 = PIN_D4,
        .pin_d3 = PIN_D3, .pin_d2 = PIN_D2, .pin_d1 = PIN_D1, .pin_d0 = PIN_D0,
        .pin_vsync = PIN_VSYNC, .pin_href = PIN_HREF, .pin_pclk = PIN_PCLK,

        .xclk_freq_hz = CONFIG_CAM_XCLK_MHZ * 1000000,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = PIXFORMAT_JPEG,
        .frame_size   = FRAME_SIZE,
        .jpeg_quality = CONFIG_CAM_JPEG_QUALITY_START,
        .fb_count     = 3,
        .fb_location  = CAMERA_FB_IN_PSRAM,
        .grab_mode    = CAMERA_GRAB_LATEST,
        /* The driver's default (w*h/5) overflows on detailed scenes at good
         * quality settings, which silently drops frames. PSRAM is plentiful. */
        .jpeg_buffer_size = (size_t)resolution[FRAME_SIZE].width *
                            resolution[FRAME_SIZE].height / 2,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err == ESP_ERR_NOT_SUPPORTED) {
        /* No JPEG encoder on this sensor (the driver logged which one): take
         * raw frames and encode them here. A failed init has cleaned up. */
        ESP_LOGW(TAG, "no hardware JPEG: retrying with raw frames, encoded on the ESP32");
        s_soft = true;
        cfg.pixel_format = camera_is_grayscale() ? PIXFORMAT_GRAYSCALE : PIXFORMAT_YUV422;
        /* Leave the driver's PSRAM DMA mode off. It saves the driver's copy
         * of each frame, but at 12 MB/s of raw VGA it lost bytes: frames came
         * out in shifted bands with green and purple seams. The copy path
         * checks each frame's length and drops short ones. */
        err = esp_camera_init(&cfg);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: %s", esp_err_to_name(err));
        return err;
    }

    s_sensor = esp_camera_sensor_get();
    if (!s_sensor) return ESP_FAIL;
    /* The driver lowers sizes the sensor can't do to its largest (GC0308: VGA). */
    s_frame_size = s_sensor->status.framesize;

    if (is_ov(s_sensor)) {
        tune_sensor(s_sensor);
    } else {
        tune_other_sensor(s_sensor);
    }

    const uint32_t period_us = measure_frame_period_us(8);
#if FLICKER_US
    if (is_ov(s_sensor)) set_flicker(s_sensor, period_us);
#endif

#if defined(CONFIG_CAM_EXPOSURE_MOTION) && FLICKER_US
    const char *exposure = "whole-flicker-cycle";
#elif defined(CONFIG_CAM_EXPOSURE_MOTION)
    const char *exposure = "fixed short";
#elif FLICKER_US
    const char *exposure = "auto";
#else
    const char *exposure = "daylight auto";
#endif
    if (!is_ov(s_sensor)) exposure = "sensor's auto";

    char gain[24] = "";
    if (is_ov(s_sensor)) snprintf(gain, sizeof(gain), ", gain ceiling %dx", GAIN_CEILING_X);
    const camera_sensor_info_t *info = esp_camera_sensor_get_info(&s_sensor->id);
    ESP_LOGI(TAG, "%s %dx%d %s JPEG q=%d, xclk %d MHz, sensor %.1f fps, %s exposure%s%s",
             info ? info->name : "sensor",
             camera_width(), camera_height(), s_soft ? "software" : "hardware",
             CONFIG_CAM_JPEG_QUALITY_START, CONFIG_CAM_XCLK_MHZ,
             period_us ? 1e6 / period_us : 0.0, exposure, gain,
             camera_is_grayscale() ? ", grayscale" : "");

    /* Flush frames captured before the exposure change. */
    measure_frame_period_us(3);

    if (s_soft) return soft_jpeg_start();
    return ESP_OK;
}

/* ---- Frames for the sender ---------------------------------------------- */

bool camera_frame_get(camera_frame_t *f)
{
    if (!s_soft) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) return false;
        *f = (camera_frame_t){
            .buf = fb->buf, .len = fb->len, .capture_us = fb_time_us(fb),
            .quality = s_quality, .priv = fb,
        };
        return true;
    }

    if (xSemaphoreTake(s_ready_sem, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
    taskENTER_CRITICAL(&s_slot_lock);
    const int r = s_ready;
    s_ready = -1;
    s_sending = r;
    taskEXIT_CRITICAL(&s_slot_lock);
    if (r < 0) return false;

    const soft_slot_t *slot = &s_slot[r];
    *f = (camera_frame_t){
        .buf = slot->buf, .len = slot->len, .capture_us = slot->capture_us,
        .quality = slot->quality, .priv = NULL,
    };
    return true;
}

void camera_frame_return(camera_frame_t *f)
{
    if (!s_soft) {
        esp_camera_fb_return((camera_fb_t *)f->priv);
        return;
    }
    taskENTER_CRITICAL(&s_slot_lock);
    s_sending = -1;
    taskEXIT_CRITICAL(&s_slot_lock);
}

void camera_set_quality(int quality)
{
    s_quality = quality;   /* the encoder task picks it up before its next frame */
    if (!s_soft && s_sensor) s_sensor->set_quality(s_sensor, quality);
}

bool     camera_soft_jpeg(void)       { return s_soft; }
uint32_t camera_frames_encoded(void)  { return s_encoded; }

int camera_width(void)  { return resolution[s_frame_size].width; }
int camera_height(void) { return resolution[s_frame_size].height; }

bool camera_is_grayscale(void)
{
#ifdef CONFIG_CAM_GRAYSCALE
    return true;
#else
    return false;
#endif
}
