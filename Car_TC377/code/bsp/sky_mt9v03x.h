#ifndef SKY_MT9V03X_H
#define SKY_MT9V03X_H

#include <stdint.h>

/* 0 off; 1 read chip ID on I2C; 2 configure MT9V034 and capture using P5 FV and PCLK. */
#ifndef SKY_CAMERA_MODE
#define SKY_CAMERA_MODE 2
#endif
#if SKY_CAMERA_MODE < 0 || SKY_CAMERA_MODE > 2
#error "Select camera mode 0, 1 or 2"
#endif

#define SKY_CAMERA_WIDTH  188u
#define SKY_CAMERA_HEIGHT 80u

typedef enum {
    SKY_CAMERA_OFF, SKY_CAMERA_BUS_BUSY, SKY_CAMERA_NO_ACK, SKY_CAMERA_PROBED,
    SKY_CAMERA_UNSUPPORTED, SKY_CAMERA_CONFIG_ERROR, SKY_CAMERA_NO_FRAME,
    SKY_CAMERA_BAD_FRAME, SKY_CAMERA_FRAME_READY
} sky_camera_status_t;

typedef struct {
    uint32_t seq, t_capture_us, dropped;
    uint16_t chip_id, pixel_count;
    uint8_t address_7bit, status, latest_slot, request_lost;
    uint16_t raw_count;
} sky_camera_diagnostics_t;

#if SKY_CAMERA_MODE
extern volatile sky_camera_diagnostics_t g_sky_camera;
void sky_mt9v03x_init(void);
#endif

#if SKY_CAMERA_MODE == 2
/* CPU1 only. A published slot remains intact until a newer complete frame is published. */
extern uint8_t g_sky_camera_pixels[2][SKY_CAMERA_WIDTH * SKY_CAMERA_HEIGHT + 1u];
uint8_t sky_mt9v03x_poll(void);
#endif

#endif
