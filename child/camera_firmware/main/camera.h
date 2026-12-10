#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_camera.h"

/* One JPEG frame, ready to send. */
typedef struct {
    const uint8_t *buf;
    size_t         len;
    uint64_t       capture_us;   /* esp_timer time at the start of capture (VSYNC) */
    int            quality;      /* JPEG quality it was made with (lower = better) */
    void          *priv;
} camera_frame_t;

/* Initializes the sensor for JPEG streaming and applies the menuconfig
 * settings (resolution, flips, exposure, gain). Sensors without a hardware
 * JPEG encoder (GC0308) send raw frames, and an encoder task on core 1
 * turns them into JPEG. */
esp_err_t camera_start(void);

/* Waits for the newest JPEG frame. Returns false if none came within ~1 s.
 * Hand every frame back with camera_frame_return() before the next get. */
bool camera_frame_get(camera_frame_t *frame);
void camera_frame_return(camera_frame_t *frame);

/* Changes the JPEG quality (lower = better, 4-63); takes effect within a frame. */
void camera_set_quality(int quality);

int  camera_width(void);
int  camera_height(void);
bool camera_is_grayscale(void);

/* True when the ESP32 encodes the JPEG (the sensor has no encoder). */
bool camera_soft_jpeg(void);
/* Frames the software encoder has finished since boot; 0 with hardware JPEG. */
uint32_t camera_frames_encoded(void);
