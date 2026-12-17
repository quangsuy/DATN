// drive.h - Dong co (DRV8833) + encoder + MPU6050 -> odometry (x, y, theta)
#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float x_mm;
    float y_mm;
    float theta;   // rad, khung ban co (y xuong): 0 = +x, duong = xoay cung chieu kim dong ho
} Pose;

extern Pose g_pose;
extern float g_yaw_offset;
extern float g_path_mm;

void drive_init(void);
// left/right: -255..255 (am = lui). Ap dung dao chieu theo config.
void drive_set(float left, float right, bool segmentRampApplied = false);
void drive_stop(void);
// Goi thuong xuyen (>=100Hz): doc encoder + gyro, cap nhat g_pose.
void drive_update(void);
void drive_encoder_get_ticks(int32_t *ticksA, int32_t *ticksB);
void drive_set_position(float x_mm, float y_mm);
void drive_set_heading(float theta);
void drive_sync_heading_from_aruco(int16_t heading_mrad);
bool drive_gyro_ok(void);
float wrap_angle_rad(float angle);
float drive_wrap_pi(float a);
float get_robot_heading_rad(void);
// Chan doan chieu quay: so sanh goc quay do gyro va do encoder trong luc xe xoay tai cho
void drive_probe_reset(void);
void drive_probe_get(float *gyro_rad, float *enc_rad);
void drive_flip_gyro_sign(void);
float drive_gyro_sign_runtime(void);
void drive_disable_gyro(void);

float drive_yaw_rate_rad_s(void);
float drive_gyro_heading_rad(void);
