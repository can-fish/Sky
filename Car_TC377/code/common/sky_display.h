#ifndef SKY_DISPLAY_H
#define SKY_DISPLAY_H
#include "code/common/sky_contracts.h"

#ifndef SKY_TFT_ENABLED
#define SKY_TFT_ENABLED 1
#endif

typedef enum { UI_MENU, UI_CAMERA, UI_SENSORS, UI_DRIVE } sky_page_t;
typedef struct {
    uint32_t time_us, generation, rpm, target, speed_mm_s;
    sky_dl1b_sample_t tof;
    int16_t roll, pitch, yaw;
    uint16_t pulse;
    uint8_t page, selected, app, fault, ground;
    uint8_t imu, cal, attitude, gps, sats, speed_valid, fb, servo;
} sky_panel_data_t;
typedef struct { uint32_t generation, time_us; } sky_panel_stamp_t;

typedef struct {
    uint32_t generation, last_update;
    uint8_t enabled, page, selected, candidate, count, armed, start_held, running, manual;
} sky_menu_t;

#endif
