// =============================================================
// config.h - Cau hinh phan cung + thong so xe (ESP32-WROOM-32D)
// Chan GPIO lay tu schematic "Sheet2 (1).SchDoc".
// Robot tu nhan dang ID theo MAC trong common/robot_macs.h; khong can doi ID
// khi nap.
// =============================================================
#pragma once
#include "../common/robot_macs.h"
#include <stdint.h>

// ----- Nhan dang -----------------------------------------------
extern uint8_t g_robotId;
#define ESPNOW_CHANNEL 1 // phai trung Coordinator

// MAC Coordinator (ESP32-CAM) - peer duy nhat cua xe
// static const uint8_t COORDINATOR_MAC[6] = {0xD4, 0xE9, 0xF4, 0xE9, 0x41, 0x9C};
static const uint8_t COORDINATOR_MAC[6] = {0x38, 0x18, 0x2B, 0xB1, 0xBC, 0xE4};

// ----- Chan GPIO (theo schematic) --------------------------------
#define PIN_A_IN1 33 // Dong co A (driver kieu DRV8833: PWM tren IN1/IN2)
#define PIN_A_IN2 25
#define PIN_B_IN1 26 // Dong co B
#define PIN_B_IN2 27
#define PIN_DRV_EEP 15  // nSLEEP/enable driver: HIGH = chay
#define PIN_ENC_A_A 16  // Encoder dong co A: kenh A (C1A)
#define PIN_ENC_A_B 18  //                    kenh B (C1B)
#define PIN_ENC_B_A 17  // Encoder dong co B: kenh A (C2A)
#define PIN_ENC_B_B 19  //                    kenh B (C2B)
#define PIN_NEOPIXEL 23 // 5 LED WS2812B
#define PIN_I2C_SDA 21  // MPU6050
#define PIN_I2C_SCL 22
#define NEO_COUNT 5

// ----- Hinh hoc / encoder (HIEU CHINH THUC TE) ------------------
#define WHEEL_RADIUS_MM 16.0f // Measured wheel radius (32 mm diameter)
#define WHEEL_BASE_MM 100.0f
// Robot 1 provisional scale from the logged straight run: seq 662, 432 mm odometry / 316 mm camera displacement.
// Verify against a measured rollout before using for precision positioning.
#define ENC_TICKS_PER_REV ((g_robotId == 1) ? 37.3f : 1000.0f)
// Quy uoc: A = banh TRAI, B = banh PHAI (doi neu lap nguoc)
#define MOTOR_A_IS_LEFT 1
// Doi dau neu banh quay "lui" khi lenh tien (motor) / encoder dem am khi tien
#define MOTOR_A_INVERT 0
#define MOTOR_B_INVERT 0
#define ENC_A_INVERT (g_robotId == 1)
#define ENC_B_INVERT 0

// ----- Huong ban dau khi bat nguon -------------------------------
// Dat xe trong bai do, DAU XE HUONG VAO BAN CO. Khung ban co: x sang phai, y
// xuong, goc 0 = +x. Bai trai (xe 1-3) huong +x (0); bai phai (xe 4-6) huong -x
// (pi).
#define INITIAL_HEADING_RAD ((g_robotId <= 3) ? 0.0f : 3.14159265f)

// ----- Dieu khien chuyen dong -----------------------------------
#define PWM_FREQ_HZ                                                            \
  2000 // 20 kHz khong chay duoc voi driver nay (test: quay tu ~5 kHz tro xuong)
#define PWM_MAX 255
#define MIN_DRIVE_PWM                                                          \
  65 // PWM toi thieu thang ma sat mat bat khi chay thang/giam toc vao nut
#define MAX_DRIVE_PWM                                                          \
  70 // PWM cap for both wheels during distance commands
#define MIN_TURN_PWM                                                           \
  90 // PWM toi thieu thang vung chet dong co N20 khi quay tai cho
#define MAX_TURN_PWM                                                           \
  110 // Ha toc do quay tai cho toi da (chong truot quan tinh)
#define TURN_SLOW_ZONE_RAD 0.45f // ~25 do: giam toc tuyen tinh khi sap cham goc dich
// Initial tuning for relative turns (degrees, seconds, PWM).
#define REL_TURN_MAX_RATE_DPS 110.0f
#define REL_TURN_CRAWL_RATE_DPS 28.0f
#define REL_TURN_RAMP_DPS2 160.0f
#define REL_TURN_COAST_DECEL_DPS2 260.0f
#define REL_TURN_RATE_KP 0.42f
#define REL_TURN_RATE_KI 0.90f
#define REL_TURN_RATE_KD 0.008f
#define REL_TURN_MAX_PWM 95.0f
#define SOFT_START_MS 60U
#define SEGMENT_DECEL_MM 35.0f
#define DRIVE_SOFT_START_RAMP_MS 350 // Tang muot PWM tu MIN_DRIVE_PWM len muc dat trong 400 ms dau de chong boc dau mat line
#define TURN_BRAKE_MS 20         // xung phanh nguoc nhe (ms) triet tieu quan tinh quay
#define TURN_BRAKE_PWM 65        // luc phanh nguoc nhe khi cham nguong goc dich
#define LINE_VERIFY_SETTLE_MS 45 // cho on dinh 45 ms sau khi dung de loc 5 mat TCRT5000L
#define LINE_SEEK_MAX_RAD 0.22f  // goc nhich tim vach toi da (~12.6 do) khi doc 11111 o nut bien/goc
#define LINE_SEEK_PWM 90         // xung quay cham nhich tim vach
#define LINE_SEEK_TIMEOUT_MS 900 // gioi han thoi gian nhich tim vach an toan (ms)
#define LINE_RUN_BASE_PWM 80 // toc do co so khi di thang (nut IO13)
#define LINE_RUN_MIN_BASE                                                      \
  52 // toc do co so thap nhat khi vao cua gat (tu dong giam tu 80 -> 52)
#define TURN_TOL_RAD                                                           \
  0.05f // ~2.8 do: khoa chat truc vach den, tranh lech duong cheo 45 do
#define DRIVE_TOL_MM 10.0f // ~10mm: dung muot tai tam nut ban co 450mm
#define SLOW_ZONE_MM 120.0f // giam toc muot trong 120mm cuoi truoc tam nut dich
#define DRIVE_OVERSHOOT_GUARD_MM                                               \
  30.0f // chan cung an toan neu vuot qua leg_target_mm + 30mm
#define LINE_FOLLOW_CUTOFF_BEFORE_GOAL_MM 80.0f // bam line khi cach dich > 80mm
#define INTERSECTION_ARM_BEFORE_GOAL_MM 75.0f   // kich hoat phat hien nga tu khi con <= 75mm
#define DRIVE_STOP_VERIFY_TOL_MM 35.0f // dung sai odometry sau khi dung
#define ERROR_CODE_WAYPOINT_MISSED 10   // da dung, pose odometry con xa dich
#define ERROR_CODE_OVERSHOOT 9                  // ma loi vuot qua quang duong encoder
#define KP_TURN 135.0f     // PWM / rad
#define KP_STEER 105.0f    // PWM / rad (giu huong luc chay thang)
#define STEER_LIMIT_PWM 45.0f

// ----- Che do chay bam line (nut IO13): PID phi tuyen + tu giam toc khi cua
// ----
#define LINE_RUN_KP 105.0f // Luc be lai toi da khi vao cua
#define LINE_RUN_KI 0.0f   // Tat I de phan hoi cua tuc thi
#define LINE_RUN_KD 4.5f   // Ham quan tinh thoat cua
#define LINE_RUN_P_CENTER                                                      \
  0.18f // Do mem vung tam (0.25..0.45): cang nho di thang cang em
#define LINE_RUN_STEER_LIMIT                                                   \
  170.0f // Gioi han |steer| cho phep banh trong quay lui khi cua gat
// Tuy chon (bo comment neu can):
// #define LINE_RUN_DIR         -1   // doi chieu lai neu xe be lai NGUOC (chay
// xa khoi line)

// ----- Cam bien bam line TCRT5000 (5 ADC: 36,39,34,35,32) --------
#define USE_LINE_FOLLOW 1
#define PIN_LINE_1 36
#define PIN_LINE_2 39
#define PIN_LINE_3 34
#define PIN_LINE_4 35
#define PIN_LINE_5 32
#define LINE_THRESHOLD 1800
#define LINE_DARK_HIGH 1 // 1: day mang den co gia tri ADC cao; 0: dao nguoc
#define LINE_PID_KP 28.0f
#define LINE_PID_KI 1.5f
#define LINE_PID_KD 18.0f
#define LINE_PID_I_LIMIT 40.0f
#define LINE_PID_DEADZONE 0.04f

// PID goc khi quay tai cho
// Tắt thành phần tích phân (KI = 0) để tránh hiện tượng tích phân dồn (windup)
// gây giật qua lại
#define TURN_PID_KP 135.0f
#define TURN_PID_KI 0.0f
#define TURN_PID_KD 22.0f
#define TURN_PID_I_LIMIT 25.0f
#define PHASE_TIMEOUT_MS 12000 // qua han -> bao loi
#define SETTLE_MS 120

// ----- Con quay MPU6050 (lap nguoc dau ve duoi xe 180 do = PI rad so voi QR)
// ---
#define USE_GYRO 1 // 0 = chi dung encoder
#define MPU_MOUNT_YAW_OFFSET_RAD                                               \
  3.14159265f // bu goc lap nguoc 180 do (pi rad) ve duoi xe
// =============================================================
// CAU HINH CHIEU GYRO VA CHIEU QUAY MOTOR THEO TUNG XE (TEST 5 GIAY):
// 1. GYRO_Z_SIGN (+1.0f hoac -1.0f): Dat xe tren ban, xoay tay xe cung chieu kim dong ho (CW) +45 do.
//    Xem log yaw_rad: neu yaw_rad TANG (+) la dung; neu yaw_rad GIAM (-) thi dao dau GYRO_Z_SIGN.
// 2. MOTOR_TURN_SIGN / ROBOT_N_TURN_DIR_SIGN (+1.0f hoac -1.0f): Tren Web Debug, ra lenh quay phai (CW).
//    Neu xe nhich quay sang trai (nguoc chieu), firmware tu dong lat chieu 1 lan va in log;
//    hay doi dau ROBOT_N_TURN_DIR_SIGN cua xe do (+1.0f <-> -1.0f) de luu co dinh.
// =============================================================
#ifndef GYRO_Z_SIGN
#define GYRO_Z_SIGN 1.0f // chieu duong truc Z cua chip MPU6050 (CCW tu tren nhin xuong)
#endif
#define MPU_GYRO_Z_SIGN GYRO_Z_SIGN
#define MPU_ACCEL_XY_SIGN                                                      \
  (-1.0f) // dao dau X/Y neu doc gia toc ngang do chip xoay 180 do
#define GYRO_SIGN                                                              \
  (-1.0f * MPU_GYRO_Z_SIGN) // khung ban co +Y huong xuong -> CW la duong
#define GYRO_WEIGHT 0.85f   // ti trong gyro khi ket hop voi encoder (0..1)

// Ma loi firmware: 1 lenh/thu tu sai, 2 timeout pha, 3 encoder dung, 5 gyro
// mat, 6 chua dong bo, 7 E-stop, 8 phan hoi goc quay sai chieu (xe quay vong
// tron ma khong hoi tu).
#ifndef MOTOR_TURN_SIGN
#define MOTOR_TURN_SIGN 1.0f // dau PWM mac dinh khi quay cung chieu kim dong ho (CW)
#endif
#define TURN_DIR_SIGN MOTOR_TURN_SIGN
#define ROBOT_1_TURN_REVERSE_TRIM_PWM 10.0f
#define ROBOT_1_TURN_DIR_SIGN (-1.0f)
#define ROBOT_2_TURN_DIR_SIGN MOTOR_TURN_SIGN
#define ROBOT_3_TURN_DIR_SIGN MOTOR_TURN_SIGN
#define ROBOT_4_TURN_DIR_SIGN MOTOR_TURN_SIGN
#define ROBOT_5_TURN_DIR_SIGN MOTOR_TURN_SIGN
#define ROBOT_6_TURN_DIR_SIGN MOTOR_TURN_SIGN
// Tang WAYPOINT_STALL_TIMEOUT_MS len 2500ms de khong bao nham error_code_3 khi
// xe giam toc hoac doi chieu quay.
#ifndef WAYPOINT_STALL_TIMEOUT_MS
#define WAYPOINT_STALL_TIMEOUT_MS 2500
#endif
#ifndef WAYPOINT_TIMEOUT_MS
#define WAYPOINT_TIMEOUT_MS 14000
#endif
#ifndef GYRO_READ_FAILURE_LIMIT
#define GYRO_READ_FAILURE_LIMIT 20
#endif
#ifndef ESPNOW_STATUS_RETRY_LIMIT
#define ESPNOW_STATUS_RETRY_LIMIT 2
#endif
#ifndef ESPNOW_STATUS_RETRY_DELAY_MS
#define ESPNOW_STATUS_RETRY_DELAY_MS 25
#endif
#ifndef ESPNOW_STATUS_ACK_TIMEOUT_MS
#define ESPNOW_STATUS_ACK_TIMEOUT_MS 100
#endif

// ----- Khac -----------------------------------------------------
#define HEARTBEAT_MS 3000
#define MOVING_TELEMETRY_MS                                                    \
  150 // chu ky gui goi MOVING best-effort (150ms) khi dang chay waypoint
#define CMD_QUEUE_LEN 8

// ----- Mang 5 cam bien line TCRT5000L (cho line.cpp & localize.cpp) -----
#define PIN_SENSOR_1 36 // SENSOR_VP (ngoai cung)
#define PIN_SENSOR_2 39 // SENSOR_VN
#define PIN_SENSOR_3 34 // giua
#define PIN_SENSOR_4 35
#define PIN_SENSOR_5                                                           \
  32 // ngoai cung doi dien (tat ca la ADC1, chay duoc cung WiFi)

#define SENSOR_PITCH_MM 17.78f  // PCB: 700 mil giua 2 cam bien lien tiep
#define SENSOR1_IS_RIGHT 1      // cam bien 1 o BEN PHAI xe (nhin tu tren xuong)
#define SENSOR_FORWARD_MM 40.0f // khoang cach tu truc banh toi mang cam bien
#define LINE_IS_DARK 1          // 1 = vach TOI tren nen SANG; 0 = nguoc lai
#define SENSOR_MIN_CONTRAST 300 // chenh lech ADC toi thieu giua vach va nen
#define SENSOR_ADAPT_RATE 0.0002f
#define SENSOR_FIXED_CAL 0
#define SENSOR_FIXED_LO 500
#define SENSOR_FIXED_HI 2800
#define SENSOR_DEBUG 0

// ----- Hieu chinh vi tri bang vach (luoi chuan 450 mm, duong cheo 636.4 mm)
// -----
#define BOARD_NODE_SPACING_MM 450.0f
#define LINE_WIDTH_MM 30.0f
#define LINE_NODE_RADIUS_MM 60.0f
#define SNAP_RADIUS_MM 75.0f
#define SNAP_MAX_MM 80.0f
#define SNAP_GAIN 0.85f
#define CROSS_MIN_SENSORS 3
#define CROSS_FULL_SENSORS 5
#define CROSS_CAPTURE_RATIO 0.85f
#define CROSS_MAX_LEN_MM 65.0f
#define LINE_POS_BLEND 0.03f
#define LINE_HEADING_GAIN 0.0001f
#define LINE_DEADBAND_MM 4.0f
#define LINE_MAX_CORR_MM 3.0f
#define LINE_NODE_GUARD_MM 45.0f
// Khoa PID bam line trong 55 mm dau tien khi roi tam nut (cam bien con de len cum vach giao 45 do):
// xe giu huong bang gyro, sau do moi bat PID bam line day du.
#define LINE_NODE_EXIT_GUARD_MM 55.0f
