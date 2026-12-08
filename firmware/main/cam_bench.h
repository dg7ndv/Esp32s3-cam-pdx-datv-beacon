/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Feasibility test of the live video: OV3660 camera in YUV422 + software H.264 encoder (esp_h264), on core 1. */
#pragma once
#include <stdint.h>

/* w x h: 320x240, 320x192, 320x176 (crops of QVGA) or 640x480, 640x352 (crops of VGA); returns 0 on success */
int pdx_cam_bench(int w, int h, int frames, int kbps, int fps);
