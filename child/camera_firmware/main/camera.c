/* camera.c — XIAO ESP32-S3 Sense camera setup for low-blur JPEG streaming.
 *
 * The sensor encodes JPEG in hardware, so the ESP32 only moves bytes and the
 * CPU stays free for Wi-Fi. Three PSRAM frame buffers with GRAB_LATEST let the
 * sensor keep capturing while a frame is being sent; the sender always gets
 * the newest frame, so latency doesn't build up when the link slows.
 */
#include "camera.h"

#include "esp_log.h"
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

static sensor_t *s_sensor;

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

/* Shortest gap between consecutive frames = the sensor's frame period.
 * Also flushes frames captured before the settings above took effect. */
static uint32_t measure_frame_period_us(int frames)
{
    uint64_t last = 0;
    uint32_t best = 0;
    for (int i = 0; i < frames; i++) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) continue;
        const uint64_t t = (uint64_t)fb->timestamp.tv_sec * 1000000ULL + fb->timestamp.tv_usec;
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

esp_err_t camera_start(void)
{
    const camera_config_t cfg = {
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
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: %s", esp_err_to_name(err));
        return err;
    }

    s_sensor = esp_camera_sensor_get();
    if (!s_sensor) return ESP_FAIL;

    tune_sensor(s_sensor);

    const uint32_t period_us = measure_frame_period_us(8);
#if FLICKER_US
    set_flicker(s_sensor, period_us);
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
    ESP_LOGI(TAG, "%s %dx%d JPEG q=%d, xclk %d MHz, %.1f fps, %s exposure, gain ceiling %dx%s",
             s_sensor->id.PID == OV3660_PID ? "OV3660" :
             s_sensor->id.PID == OV2640_PID ? "OV2640" : "sensor",
             camera_width(), camera_height(), CONFIG_CAM_JPEG_QUALITY_START,
             CONFIG_CAM_XCLK_MHZ, period_us ? 1e6 / period_us : 0.0,
             exposure, GAIN_CEILING_X, camera_is_grayscale() ? ", grayscale" : "");

    /* Flush frames captured before the exposure change. */
    measure_frame_period_us(3);
    return ESP_OK;
}

void camera_set_quality(int quality)
{
    if (s_sensor) s_sensor->set_quality(s_sensor, quality);
}

int camera_width(void)  { return resolution[FRAME_SIZE].width; }
int camera_height(void) { return resolution[FRAME_SIZE].height; }

bool camera_is_grayscale(void)
{
#ifdef CONFIG_CAM_GRAYSCALE
    return true;
#else
    return false;
#endif
}
