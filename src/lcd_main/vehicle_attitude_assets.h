// Gerado por tools/vehicle_attitude_assets/build_assets.py - NAO EDITAR A MAO.
// Regenere com: python build_assets.py (ver README.md nessa pasta)
#ifndef VEHICLE_ATTITUDE_ASSETS_H
#define VEHICLE_ATTITUDE_ASSETS_H

#include "lvgl.h"

#define ATTITUDE_ROLL_CAUTION_DEG 25.0f
#define ATTITUDE_ROLL_DANGER_DEG 30.0f
#define ATTITUDE_PITCH_CAUTION_DEG 30.0f
#define ATTITUDE_PITCH_DANGER_DEG 35.0f
#define ATTITUDE_SCALE_MAX_DEG 45.0f

extern const lv_img_dsc_t img_tb_roll;
extern const lv_img_dsc_t img_tb_pitch;
extern const lv_img_dsc_t img_tb_top;
extern const lv_img_dsc_t img_tb_roll_bg;
extern const lv_img_dsc_t img_tb_pitch_bg;
extern const lv_img_dsc_t img_tb_compass_bg;
extern const lv_img_dsc_t img_tb_compass_rose;

#endif // VEHICLE_ATTITUDE_ASSETS_H
