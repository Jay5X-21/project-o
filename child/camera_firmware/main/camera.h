#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "esp_camera.h"

/* Initializes the sensor for JPEG streaming and applies the menuconfig
 * settings (resolution, flips, exposure, gain). */
esp_err_t camera_start(void);

/* Changes the sensor's JPEG quality (lower = better); takes effect within a frame. */
void camera_set_quality(int quality);

int  camera_width(void);
int  camera_height(void);
bool camera_is_grayscale(void);
