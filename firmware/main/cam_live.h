/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * H.264 video 320x180 (16:9, central crop of the 320x240 sources) generated live on core 1: OV3660 camera full screen, camera in PiP on a background image,
 * or a still image (static custom test card); software encoder esp_h264. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define PDX_CAM_W 320
#define PDX_CAM_H 180                 /* 16:9 (06/11): rows 30..209 of the QVGA camera and of the 320x240 images */
#define PDX_SRC_H 240
#define PDX_SRC_Y0 ((PDX_SRC_H - PDX_CAM_H) / 2)

typedef enum { PDX_SRC_CAM, PDX_SRC_PIP, PDX_SRC_IMG } pdx_live_src_t;

typedef void (*pdx_cam_overlay_fn)(uint8_t *yuyv, int w, int h, void *ctx);

/* horizontal / vertical flip of the camera image: takes effect from the next pdx_cam_live_init */
void pdx_cam_set_flip(bool h, bool v);
/* encoder (and camera if needed; the camera is initialized only once). To be called from core 1. */
const char *pdx_cam_live_init(int fps, int kbps, bool camera);
/* frees the encoder and the working image (the camera stays on): after PARROTDUMP, to have PSRAM for a new RXDEC */
void pdx_cam_live_release(void);
/* composes a frame (bg = 320x240 YUYV image for PiP and IMG, its central 320x180 band is used), applies the overlay and encodes it into out;
 * returns the bytes (0 = error) */
uint32_t pdx_cam_live_frame(pdx_live_src_t src, const uint8_t *bg, uint8_t *out, uint32_t cap, pdx_cam_overlay_fn ovl,
                            void *ctx, uint32_t *t_cap_us, uint32_t *t_enc_us);
