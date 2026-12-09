// =============================================================
// espnow_protocol.h  -  Coordinator <-> Robot binary protocol
// Transmitted over ESP-NOW (max 250 bytes per frame)
// =============================================================
#pragma once
#include <stdint.h>

#define ROBOT_BATTERY_UNAVAILABLE 0xFF
#define ROBOT_RSSI_UNAVAILABLE    (-127)

// ----- Command types (Coordinator -> Robot) -------------------
typedef enum : uint8_t {
    ROBOT_CMD_DRIVE          = 0x07,  // x_mm/y_mm: signed PWM; heading_mrad: lease ms; wp_count: line assist
    ROBOT_CMD_TURN           = 0x08, // x_mm: clockwise magnitude mrad; wp_count: 1 right
    ROBOT_CMD_WAYPOINT       = 0x01,
    ROBOT_CMD_EMERGENCY_STOP = 0x02,
    ROBOT_CMD_PING           = 0x03,
    ROBOT_CMD_SET_LED        = 0x04,  // Đặt màu 5 LED RGB trên thân xe
    ROBOT_CMD_LINE_RUN       = 0x05,  // speed: 1 = bat, 0 = tat che do bam line
    ROBOT_CMD_STATUS_LED     = 0x06,  // speed: 1 = bat, 0 = tat LED trang thai GPIO2
} RobotCmdType;

// ----- Status codes (Robot -> Coordinator) -------------------
typedef enum : uint8_t {
    ROBOT_STATUS_IDLE    = 0,
    ROBOT_STATUS_MOVING  = 1,
    ROBOT_STATUS_REACHED = 2,  // arrived at intermediate waypoint
    ROBOT_STATUS_ARRIVED = 3,  // arrived at final destination
    ROBOT_STATUS_ERROR   = 4,
    ROBOT_STATUS_PONG    = 5,
    ROBOT_STATUS_TURNING = 6,
    ROBOT_STATUS_TURN_DONE = 7,
    ROBOT_STATUS_TURN_FAILED = 8,
} RobotStatusCode;

// ----- Coordinator -> Robot command packet (18 bytes) ----------
typedef struct __attribute__((packed)) {
    uint8_t  cmd_type;      // RobotCmdType
    uint8_t  robot_id;      // 1-6 (robot validates its own ID)
    uint8_t  move_id;       // move ID; PING uses high ping-token byte
    uint8_t  wp_index;      // waypoint index; PING uses low ping-token byte
    uint8_t  wp_count;      // total waypoints
    int16_t  x_mm;          // target X (mm)
    int16_t  y_mm;          // target Y (mm)
    int16_t  heading_mrad;  // target heading (milli-radians)
    uint8_t  speed;         // PWM speed 0-255
    uint8_t  reserved[6];   // padding -> tong 18 byte (1+1+1+1+1+2+2+2+1+6)
} RobotCmdPacket;           // sizeof = 18

// ----- Coordinator -> Robot LED color packet (18 bytes) -------
// cmd_type = ROBOT_CMD_SET_LED (0x04). Robot dat mau cho 5 LED RGB tren than xe.
// Giu 18 byte de moi goi Coordinator->Robot cung kich thuoc; robot doc byte dau (cmd_type) de phan loai.
typedef struct __attribute__((packed)) {
    uint8_t  cmd_type;      // ROBOT_CMD_SET_LED = 0x04
    uint8_t  robot_id;      // 1-6
    uint8_t  r;             // Red   0-255
    uint8_t  g;             // Green 0-255
    uint8_t  b;             // Blue  0-255
    uint8_t  brightness;    // Do sang chung 0-255
    uint8_t  reserved[12];  // padding -> tong 18 byte
} RobotLedPacket;           // sizeof = 18

// ----- Bit encoding for RobotStatusPacket.line_state (1 byte) --
//   Bits 0..4 : 5-bit sensor pattern S1..S5 (bit4=S1 .. bit0=S5; 0 = black line, 1 = white background, e.g. 0b11011 = 27 -> "11011")
//   Bit  5    : contrast_ok (1 = sensor array has valid white/black contrast)
//   Bit  6    : line_verified (1 = 5-bit pattern matches expected node/corridor geometry)
#define LINE_STATE_BITS_MASK    0x1FU
#define LINE_STATE_CONTRAST_OK  (1U << 5)
#define LINE_STATE_VERIFIED     (1U << 6)
#define LINE_STATE_DEFAULT_WHITE 0x1FU

// ----- Robot -> Coordinator status packet (28 bytes) ----------
typedef struct __attribute__((packed)) {
    uint8_t  robot_id;      // 1-6
    uint8_t  status;        // RobotStatusCode
    uint8_t  move_id;       // echoes move_id; PONG echoes ping-token high byte
    uint8_t  wp_index;      // echoes waypoint; PONG echoes ping-token low byte
    uint8_t  battery_pct;   // 0-100 %, 0xFF = chua co mach do
    int8_t   rssi_dbm;      // RSSI Coordinator gan nhat xe do duoc, -127 = unavailable
    uint8_t  error_code;    // 0 = no error
    uint8_t  line_state;    // bits0..4=S1..S5 (0=black,1=white), bit5=contrast_ok, bit6=line_verified
    float    x_mm;          // odometry X (mm)
    float    y_mm;          // odometry Y (mm)
    float    yaw_rad;       // odometry heading (rad)
    int32_t  encoder_ticks_a; // raw cumulative ticks
    int32_t  encoder_ticks_b;
} RobotStatusPacket;        // sizeof = 28

static_assert(sizeof(RobotCmdPacket)    == 18, "RobotCmdPacket size mismatch");
static_assert(sizeof(RobotLedPacket)    == 18, "RobotLedPacket size mismatch");
static_assert(sizeof(RobotStatusPacket) == 28, "RobotStatusPacket size mismatch");
