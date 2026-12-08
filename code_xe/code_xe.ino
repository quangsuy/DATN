// =============================================================
// code_xe.ino - Firmware xe tự hành Three Men's Morris (ESP32-WROOM-32D)
//
// Luồng: Pi -> Coordinator (ESP32-CAM) -> ESP-NOW -> XE
//   ROBOT_CMD_WAYPOINT : đi tới điểm (x_mm,y_mm) trong khung bàn cờ
//   ROBOT_CMD_SET_LED  : đổi màu 5 LED
//   ROBOT_CMD_EMERGENCY_STOP / ROBOT_CMD_PING
// Xe -> Coordinator: RobotStatusPacket (REACHED/ARRIVED mỗi waypoint, IDLE/MOVING heartbeat)
//
// Chuyển động: quay tại chỗ hướng về điểm đích (PID góc, dùng gyro)
//              -> chạy thẳng (PID bám line nếu thấy line, ngược lại P theo heading)
//              -> dừng. Waypoint index 0 chỉ cập nhật vị trí (x,y) bắt đầu, không chạy.
// Thư viện cần: "Adafruit NeoPixel". Board: ESP32 Dev Module.
// Học line, đọc cảm biến và PID nằm trong PID.cpp / PID.h.
//
// [THÊM HỌC LINE] Học line (line đen, nền trắng) bằng NÚT NHẤN GPIO4 (IO14 không dùng):
//   Nút IO4: nhấn 1 lần = bắt đầu học, nhấn lần nữa = kết thúc (xe phải đang đứng yên).
//   Báo trạng thái bằng LED xanh IO2 (KHÔNG đụng dải WS2812B nên giữ nguyên màu phe/lệnh từ Pi):
//   IO2 nháy nhanh = đang học, sáng 1.5s = học xong; học lỗi = dải LED nháy đỏ (led_flash_error, tự khôi phục màu).
// [THÊM CHẠY BÁM LINE] Nút IO13: nhấn 1 lần = xe chạy bám line đen (độc lập waypoint/gyro), nhấn lần nữa = dừng.
//   Tự dừng khi mất line, hết 15s, có lệnh waypoint, nhấn IO4, hoặc EMERGENCY_STOP.
//   LED IO2 sáng liên tục khi đang chạy. Serial: 'R' = chạy/dừng, 'M' = thử động cơ chạy tiến 0.5s.
//   Vẫn giữ lệnh Serial 115200 để gỡ lỗi:
//   'L' : bắt đầu học -> dùng TAY đẩy xe lướt ngang qua line đen sao cho CẢ 5 mắt
//         đều đi qua nền trắng và line đen -> gõ 'L' lần nữa (hoặc chờ hết thời gian) để kết thúc.
//   'P' : in giá trị thô / đã chuẩn hoá / sai số line để kiểm tra.
//   'X' : xoá dữ liệu học, quay về ngưỡng cố định LINE_THRESHOLD.
// Dữ liệu học lưu vào NVS (Preferences) và tự nạp lại khi bật nguồn.
// Không thêm/đổi chân GPIO nào; các phần khác giữ nguyên.
// =============================================================
#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "espnow_protocol.h"
#include "drive.h"
#include "led.h"
#include "comms.h"
#include "PID.h"

enum NavState { NAV_IDLE, NAV_TURN, NAV_LINE_SEEK, NAV_DRIVE, NAV_FINAL_TURN };

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ---------------- Trạng thái điều hướng ----------------
static NavState s_nav = NAV_IDLE;
static float    s_goalX = 0, s_goalY = 0;                 // toạ độ đích (mm)
static uint8_t  s_moveId = 0, s_wpIndex = 0, s_wpCount = 1, s_speed = 120;
static uint32_t s_phaseStart = 0, s_waypointStart = 0, s_lastHeartbeat = 0, s_lastMovingTelemetry = 0, s_settleUntil = 0;
static bool     s_settling = false;
static bool     s_positionSynced = false;
static bool     s_identityValid = false;
static bool     s_commsReady = false;
static bool     s_piControlActive = false, s_estopActive = false;
static float    s_goalHeading = 0.0f;
static bool     s_haveLastAck = false;
static uint8_t  s_lastAckMove = 0, s_lastAckWp = 0, s_lastAckCount = 0, s_lastAckStatus = ROBOT_STATUS_IDLE;
static bool     s_expectTickA = false, s_expectTickB = false;
static int32_t  s_lastTicksA = 0, s_lastTicksB = 0;
static uint32_t s_lastProgressA = 0, s_lastProgressB = 0;

// ---- Chan doan quay tai cho (tu phat hien nguoc chieu gyro / dong co) ----
static float    s_turnSign = TURN_DIR_SIGN;      // +1: lenh (L+,R-) = quay cung chieu kim dong ho (goc tang)
static bool     s_probeDone = false, s_flippedGyro = false, s_flippedMotor = false;
static float    s_probeCmd = 0.0f;               // tich luy (huong lenh * thoi gian)
static uint32_t s_turnStartMs = 0, s_turnLastMs = 0, s_turnPrintMs = 0;
static float    s_turnAccum = 0.0f, s_turnLastTheta = 0.0f;   // tong goc da quay (rad) trong pha
static float    s_turnEntryHeading = 0.0f;       // goc truoc pha NAV_TURN de in log chan doan
static float    s_lastTurnDir = 0.0f;            // chieu quay cuoi cung (+1/-1) de phat xung phanh nguoc nhe
static uint32_t s_turnBrakeUntil = 0;            // moc thoi gian ket thuc xung phanh nguoc (ms)

// ---- Bo dem quang duong Encoder doc lap cho tung doan (NAV_DRIVE) ----
static float    s_legTargetMm = 0.0f;            // quang duong muc tieu (450 mm hoac 636.4 mm)
static int32_t  s_legStartTickA = 0, s_legStartTickB = 0;
static const char *s_driveStopReason = "STOP_BY_ENCODER";

// ---- Trang thai kiem tra bitmask TCRT5000L theo loai nut & nhich tim vach (NAV_LINE_SEEK) ----
static BoardNodeKind s_turnNodeKind = NODE_KIND_UNKNOWN;
static NavState      s_seekReturnPhase = NAV_DRIVE;
static float         s_seekOriginHeading = 0.0f;
static float         s_seekTargetHeading = 0.0f;
static float         s_seekDir = 1.0f;
static uint32_t      s_seekStartMs = 0;

static const char *node_kind_str(BoardNodeKind k) {
    switch (k) {
        case NODE_KIND_BAY:    return "NODE_BAY";
        case NODE_KIND_EDGE:   return "NODE_EDGE";
        case NODE_KIND_CORNER: return "NODE_CORNER";
        case NODE_KIND_CENTER: return "NODE_CENTER";
        default:               return "NODE_UNKNOWN";
    }
}

static uint8_t refresh_current_line_state(BoardNodeKind kind, float refHeadingRad, bool *verifiedOut) {
    const uint8_t st = pid_build_line_state_byte(kind, refHeadingRad, verifiedOut);
    comms_set_line_state(st);
    return st;
}

static float nav_leg_traveled_mm(void) {
    int32_t ta = 0, tb = 0;
    drive_encoder_get_ticks(&ta, &tb);
    const float mmPerTick = (2.0f * (float)M_PI * WHEEL_RADIUS_MM) / ENC_TICKS_PER_REV;
    const float dA = fabsf((float)(ta - s_legStartTickA));
    const float dB = fabsf((float)(tb - s_legStartTickB));
    return 0.5f * (dA + dB) * mmPerTick;
}


// =============================================================

static void nav_drive_set(float left, float right) {
    drive_set(left, right);
    int32_t ticksA, ticksB;
    drive_encoder_get_ticks(&ticksA, &ticksB);
    const bool activeA = fabsf(MOTOR_A_IS_LEFT ? left : right) > 0.5f;
    const bool activeB = fabsf(MOTOR_A_IS_LEFT ? right : left) > 0.5f;
    const uint32_t now = millis();
    if (activeA && (!s_expectTickA || ticksA != s_lastTicksA)) s_lastProgressA = now;
    if (activeB && (!s_expectTickB || ticksB != s_lastTicksB)) s_lastProgressB = now;
    s_expectTickA = activeA;
    s_expectTickB = activeB;
    s_lastTicksA = ticksA;
    s_lastTicksB = ticksB;
}

static void nav_drive_stop(void) {
    nav_drive_set(0, 0);
}

static bool nav_wheels_moving(void) {
    int32_t ticksA, ticksB;
    drive_encoder_get_ticks(&ticksA, &ticksB);
    const uint32_t now = millis();
    if (s_expectTickA && ticksA != s_lastTicksA) s_lastProgressA = now;
    if (s_expectTickB && ticksB != s_lastTicksB) s_lastProgressB = now;
    s_lastTicksA = ticksA;
    s_lastTicksB = ticksB;
    if (s_expectTickA && now - s_lastProgressA >= WAYPOINT_STALL_TIMEOUT_MS) return false;
    if (s_expectTickB && now - s_lastProgressB >= WAYPOINT_STALL_TIMEOUT_MS) return false;
    return true;
}

static void reject_waypoint(const RobotCmdPacket *p, uint8_t code, const char *reason) {
    Serial.printf("[CMD] tu choi waypoint move=%u wp=%u: %s (loi %u)\n",
                  p->move_id, p->wp_index, reason, code);
    comms_send_status(ROBOT_STATUS_ERROR, p->move_id, p->wp_index, code);
}

// -------------------------------------------------------------
// finish_waypoint: kết thúc waypoint hiện tại, dừng xe và báo về Coordinator.
// -------------------------------------------------------------
static void finish_waypoint(void) {
    nav_drive_stop();
    s_nav = NAV_IDLE;
    s_settling = false;
    const bool last = (s_wpIndex + 1 >= s_wpCount);
    const uint8_t status = last ? ROBOT_STATUS_ARRIVED : ROBOT_STATUS_REACHED;
    // Cap nhat bitmask 5 mat TCRT5000L va co line_verified tai diem dung truoc khi gui ACK ve Coordinator
    const BoardNodeKind stopKind = pid_classify_board_node(g_pose.x_mm, g_pose.y_mm);
    bool lineOk = false;
    const uint8_t lineByte = refresh_current_line_state(stopKind, get_robot_heading_rad(), &lineOk);
    char bitsStr[6];
    pid_format_line_bits(lineByte & LINE_STATE_BITS_MASK, bitsStr);

    s_haveLastAck = true;
    s_lastAckMove = s_moveId;
    s_lastAckWp = s_wpIndex;
    s_lastAckCount = s_wpCount;
    s_lastAckStatus = status;
    if (last) s_piControlActive = false;
    comms_send_status(status, s_moveId, s_wpIndex, drive_gyro_ok() ? 0 : 5);
    Serial.printf("[NAV] %s wp=%u/%u pose=(%.0f,%.0f,%.1fdeg) node=%s line_bits=%s verified=%d\n",
                  last ? "ARRIVED" : "REACHED",
                  s_wpIndex + 1, s_wpCount, g_pose.x_mm, g_pose.y_mm, g_pose.theta * 57.2958f,
                  node_kind_str(stopKind), bitsStr, lineOk ? 1 : 0);
}

static void fail(uint8_t code) {
    nav_drive_stop();
    s_nav = NAV_IDLE;
    s_settling = false;
    s_positionSynced = false;
    s_haveLastAck = false;
    s_piControlActive = true;
    comms_send_status(ROBOT_STATUS_ERROR, s_moveId, s_wpIndex, code);
    Serial.printf("[NAV] LOI code=%u\n", code);
    led_flash_error();
}

static void start_phase(NavState st) {
    nav_drive_stop();
    s_nav = st;
    s_phaseStart = millis();
    s_settling = false;
    s_expectTickA = false;
    s_expectTickB = false;
    pid_reset_navigation();
    // moi pha quay: reset bo chan doan & xung phanh nguoc
    s_probeDone = false; s_probeCmd = 0.0f;
    s_turnStartMs = s_turnLastMs = millis(); s_turnPrintMs = 0;
    s_turnAccum = 0.0f;
    s_turnEntryHeading = get_robot_heading_rad();
    s_turnLastTheta = s_turnEntryHeading;
    s_lastTurnDir = 0.0f;
    s_turnBrakeUntil = 0;
    drive_probe_reset();

    if (st == NAV_TURN || st == NAV_FINAL_TURN) {
        s_turnNodeKind = pid_classify_board_node(g_pose.x_mm, g_pose.y_mm);
    }
    if (st == NAV_DRIVE) {
        s_legTargetMm = hypotf(s_goalX - g_pose.x_mm, s_goalY - g_pose.y_mm);
        drive_encoder_get_ticks(&s_legStartTickA, &s_legStartTickB);
        s_driveStopReason = "STOP_BY_ENCODER";
    }
}

// -------------------------------------------------------------
// handle_waypoint: wp 0 dong bo pose; cac waypoint sau phai theo dung thu tu.
// -------------------------------------------------------------
static void handle_waypoint(const RobotCmdPacket *p) {
    if (p->wp_count == 0 || p->wp_index >= p->wp_count || p->speed == 0) {
        reject_waypoint(p, 1, "tham so khong hop le");
        return;
    }

    if (s_haveLastAck && p->move_id == s_lastAckMove && p->wp_index == s_lastAckWp) {
        if (p->wp_count != s_lastAckCount) {
            reject_waypoint(p, 1, "wp_count khong khop goi da nhan");
        } else if (s_nav == NAV_IDLE) {
            comms_send_status(s_lastAckStatus, s_lastAckMove, s_lastAckWp, drive_gyro_ok() ? 0 : 5);
            Serial.printf("[CMD] waypoint trung lap, gui lai ACK move=%u wp=%u\n", p->move_id, p->wp_index);
        } else {
            Serial.printf("[CMD] bo qua waypoint cu bi gui lai khi dang chay move=%u wp=%u\n",
                          p->move_id, p->wp_index);
        }
        return;
    }
    if (s_nav != NAV_IDLE) {
        if (p->move_id == s_moveId && p->wp_index == s_wpIndex) {
            Serial.printf("[CMD] bo qua ban sao waypoint dang chay move=%u wp=%u\n", p->move_id, p->wp_index);
        } else {
            reject_waypoint(p, 1, "xe dang thuc hien waypoint khac");
        }
        return;
    }

    if (p->wp_index == 0) {
        pid_cancel_learning();
        pid_stop_line_run();
        s_moveId = p->move_id;
        s_wpIndex = p->wp_index;
        s_wpCount = p->wp_count;
        s_speed = p->speed;
        s_goalX = p->x_mm;
        s_goalY = p->y_mm;
        s_piControlActive = true;
        s_estopActive = false;
        drive_set_position(s_goalX, s_goalY);
        drive_sync_heading_from_aruco(p->heading_mrad);
        s_positionSynced = true;
        Serial.printf("[CMD] dong bo wp0 move=%u -> (%.0f,%.0f,%.1fdeg)\n",
                      s_moveId, s_goalX, s_goalY, get_robot_heading_rad() * 57.2958f);
        finish_waypoint();
        return;
    }

    if (!s_positionSynced) {
        reject_waypoint(p, 6, "chua dong bo vi tri bang wp 0");
        return;
    }
    if (!s_haveLastAck || s_lastAckStatus != ROBOT_STATUS_REACHED ||
        p->move_id != s_lastAckMove || p->wp_index != (uint8_t)(s_lastAckWp + 1) ||
        p->wp_count != s_lastAckCount) {
        reject_waypoint(p, 1, "wp sai thu tu hoac move_id");
        return;
    }

    pid_cancel_learning();
    pid_stop_line_run();
    s_moveId = p->move_id;
    s_wpIndex = p->wp_index;
    s_wpCount = p->wp_count;
    s_speed = p->speed;
    s_goalX = p->x_mm;
    s_goalY = p->y_mm;
    s_goalHeading = wrap_angle_rad(p->heading_mrad / 1000.0f);
    s_piControlActive = true;
    s_waypointStart = millis();
    Serial.printf("[CMD] WP move=%u %u/%u -> (%.0f,%.0f) heading=%.1fdeg speed=%u\n",
                  s_moveId, s_wpIndex + 1, s_wpCount, s_goalX, s_goalY,
                  s_goalHeading * 57.2958f, s_speed);

    const float dx = s_goalX - g_pose.x_mm;
    const float dy = s_goalY - g_pose.y_mm;
    const float dist = sqrtf(dx * dx + dy * dy);
    const float curHeading = get_robot_heading_rad();
    if (dist <= DRIVE_TOL_MM) {
        if (fabsf(wrap_angle_rad(s_goalHeading - curHeading)) > TURN_TOL_RAD) start_phase(NAV_FINAL_TURN);
        else finish_waypoint();
        return;
    }
    start_phase(NAV_TURN);
}

// -------------------------------------------------------------
// handle_frame: phan loai cac lenh ESP-NOW da qua loc MAC, ID va do dai.
// -------------------------------------------------------------
static void handle_frame(const RxFrame *f) {
    Serial.printf("[RX] ESP-NOW cmd=0x%02X robot=%u\n", f->raw[0], f->raw[1]);
    switch (f->raw[0]) {
        case ROBOT_CMD_WAYPOINT: {
            RobotCmdPacket p;
            memcpy(&p, f->raw, sizeof(p));
            handle_waypoint(&p);
            break;
        }
        case ROBOT_CMD_SET_LED: {
            RobotLedPacket p;
            memcpy(&p, f->raw, sizeof(p));
            led_set(p.r, p.g, p.b, p.brightness);
            Serial.printf("[CMD] LED (%u,%u,%u) br=%u\n", p.r, p.g, p.b, p.brightness);
            break;
        }
        case ROBOT_CMD_LINE_RUN: {
            RobotCmdPacket p;
            memcpy(&p, f->raw, sizeof(p));
            pid_set_line_run(p.speed != 0);
            Serial.printf("[CMD] LINE_RUN %s\n", p.speed ? "BAT" : "TAT");
            break;
        }
        case ROBOT_CMD_STATUS_LED: {
            RobotCmdPacket p;
            memcpy(&p, f->raw, sizeof(p));
            pid_set_status_led(p.speed != 0);
            Serial.printf("[CMD] LED GPIO2 %s\n", p.speed ? "BAT" : "TAT");
            break;
        }
        case ROBOT_CMD_EMERGENCY_STOP:
            pid_cancel_learning();
            pid_stop_line_run();
            nav_drive_stop();
            comms_flush();
            s_nav = NAV_IDLE;
            s_settling = false;
            s_positionSynced = false;
            s_haveLastAck = false;
            s_piControlActive = false;
            s_estopActive = true;
            comms_send_status(ROBOT_STATUS_IDLE, s_moveId, s_wpIndex, 7);
            Serial.println("[CMD] EMERGENCY STOP; can dong bo lai bang wp0");
            break;
        case ROBOT_CMD_PING: {
            RobotCmdPacket p;
            memcpy(&p, f->raw, sizeof(p));
            comms_send_status(ROBOT_STATUS_PONG, p.move_id, p.wp_index, drive_gyro_ok() ? 0 : 5);
            break;
        }
        default:
            Serial.printf("[ESPNOW] bo qua lenh khong ho tro 0x%02X\n", f->raw[0]);
            break;
    }
}

// -------------------------------------------------------------
// run_nav: dieu khien waypoint theo pha quay, chay thang va can huong cuoi.
//
// NAV_TURN  : PID góc từ gyro, quay tại chỗ, xong -> dừng chờ SETTLE_MS -> NAV_DRIVE.
// NAV_DRIVE : base = speed (giảm dần trong SLOW_ZONE_MM); steer = PID theo lineErr nếu thấy line,
//             mất line -> P theo heading. Trái = base+steer, phải = base-steer.
// Quá PHASE_TIMEOUT_MS -> fail(2).
// -------------------------------------------------------------
static void run_nav(void) {
    if (s_nav == NAV_IDLE) return;
    if (millis() - s_phaseStart > PHASE_TIMEOUT_MS ||
        millis() - s_waypointStart > WAYPOINT_TIMEOUT_MS) { fail(2); return; }
    if (!nav_wheels_moving()) { fail(3); return; }

    const float dx = s_goalX - g_pose.x_mm;
    const float dy = s_goalY - g_pose.y_mm;
    const float dist = sqrtf(dx * dx + dy * dy);
    const float bearing = atan2f(dy, dx);
    const float curHeading = get_robot_heading_rad();
    const float targetHeading = s_nav == NAV_FINAL_TURN ? s_goalHeading : bearing;
    const float err = wrap_angle_rad(targetHeading - curHeading);

    if (s_nav == NAV_TURN || s_nav == NAV_FINAL_TURN) {
        const uint32_t nowTurnMs = millis();
        // Dang phat xung phanh nguoc nhe (active braking 20ms) de triet tieu quan tinh
        if (s_turnBrakeUntil != 0) {
            if (nowTurnMs < s_turnBrakeUntil) {
                nav_drive_set(-s_lastTurnDir * s_turnSign * TURN_BRAKE_PWM,
                              s_lastTurnDir * s_turnSign * TURN_BRAKE_PWM);
                return;
            }
            s_turnBrakeUntil = 0;
            nav_drive_stop();
            s_settling = true;
            s_settleUntil = nowTurnMs + SETTLE_MS;
            return;
        }
        if (fabsf(err) < TURN_TOL_RAD) {
            if (!s_settling) {
                if (s_lastTurnDir != 0.0f && TURN_BRAKE_MS > 0) {
                    s_turnBrakeUntil = nowTurnMs + TURN_BRAKE_MS;
                    nav_drive_set(-s_lastTurnDir * s_turnSign * TURN_BRAKE_PWM,
                                  s_lastTurnDir * s_turnSign * TURN_BRAKE_PWM);
                    return;
                }
                nav_drive_stop();
                s_settling = true;
                s_settleUntil = nowTurnMs + SETTLE_MS;
                return;
            }
            nav_drive_stop();
            if (nowTurnMs < s_settleUntil) return;

            bool lineVerified = false;
            const uint8_t lineByte = refresh_current_line_state(s_turnNodeKind, targetHeading, &lineVerified);
            const uint8_t bits5 = (uint8_t)(lineByte & LINE_STATE_BITS_MASK);
            char bitsStr[6];
            pid_format_line_bits(bits5, bitsStr);
            Serial.printf("[DIAG] %s DONE: before=%.1fdeg after=%.1fdeg tgt=%.1fdeg err=%.1fdeg node=%s bits=%s verified=%d\n",
                          s_nav == NAV_FINAL_TURN ? "NAV_FINAL_TURN" : "NAV_TURN",
                          s_turnEntryHeading * 57.2958f, curHeading * 57.2958f,
                          targetHeading * 57.2958f, err * 57.2958f,
                          node_kind_str(s_turnNodeKind), bitsStr, lineVerified ? 1 : 0);

            // Neu o NODE_EDGE hoac NODE_CORNER ma doc ra 11111 (toan trang: dau xe chia ra ngoai ban co)
            // hoac lech han nhanh o nut bien/goc -> kich hoat LINE_SEEK nhich nguoc lai toi da 0.22 rad (~12.6 do)
            if (!lineVerified &&
                (s_turnNodeKind == NODE_KIND_EDGE || s_turnNodeKind == NODE_KIND_CORNER) &&
                bits5 == LINE_STATE_DEFAULT_WHITE) {
                s_seekReturnPhase = (s_nav == NAV_FINAL_TURN) ? NAV_IDLE : NAV_DRIVE;
                s_seekOriginHeading = curHeading;
                s_seekTargetHeading = targetHeading;
                // Quay nguoc chieu vua quay de keo mui xe tro lai vach den trong ban co
                s_seekDir = (s_lastTurnDir != 0.0f) ? -s_lastTurnDir : (err >= 0.0f ? 1.0f : -1.0f);
                s_seekStartMs = nowTurnMs;
                s_settling = false;
                s_nav = NAV_LINE_SEEK;
                Serial.printf("[LINE_SEEK] Phat hien 11111 tai %s -> nhich tim vach dir=%+.0f gioi han %.1f deg\n",
                              node_kind_str(s_turnNodeKind), s_seekDir, LINE_SEEK_MAX_RAD * 57.2958f);
                return;
            }

            if (s_nav == NAV_FINAL_TURN) finish_waypoint();
            else start_phase(NAV_DRIVE);
            return;
        }
        s_settling = false;
        const float pid = pid_turn_output(err);
        float maxTurnPwm = fminf((float)MAX_TURN_PWM, fmaxf((float)MIN_TURN_PWM, s_speed * 0.8f));
        // Vung giam toc goc quay (TURN_SLOW_ZONE_RAD = 0.45 rad ~ 25 do): giam tuyen tinh xuong MIN_TURN_PWM
        const float absErr = fabsf(err);
        if (absErr < TURN_SLOW_ZONE_RAD) {
            const float ratio = absErr / TURN_SLOW_ZONE_RAD;
            maxTurnPwm = (float)MIN_TURN_PWM + (maxTurnPwm - (float)MIN_TURN_PWM) * ratio;
        }
        const float pwm = clampf(fabsf(pid), MIN_TURN_PWM, maxTurnPwm);
        const float dir = pid > 0 ? 1.0f : -1.0f;
        s_lastTurnDir = dir;

        // --- bo bao ve 1: quay qua 1,1 vong ma khong hoi tu -> bao loi 8 ngay (khong cho het timeout) ---
        const uint32_t nowMs = millis();
        const float dtTurn = (nowMs - s_turnLastMs) * 1e-3f;
        s_turnLastMs = nowMs;
        s_turnAccum += fabsf(wrap_angle_rad(curHeading - s_turnLastTheta));
        s_turnLastTheta = curHeading;
        s_probeCmd += dir * dtTurn;
        if (s_turnAccum > 2.2f * (float)M_PI) {
            Serial.printf("[TURN] LOI 8: da quay %.0f do ma sai so goc van %.1f do -> phan hoi quay sai chieu\n",
                          s_turnAccum * 57.2958f, err * 57.2958f);
            fail(8); return;
        }

        // --- bo bao ve 2: sau 0,5 s so sanh chieu quay do gyro va encoder voi chieu lenh ---
        if (!s_probeDone && nowMs - s_turnStartMs >= 500) {
            s_probeDone = true;
            float gy = 0, en = 0;
            drive_probe_get(&gy, &en);
            const float c = s_probeCmd >= 0 ? 1.0f : -1.0f;
            const bool gyMove = fabsf(gy) > 0.05f, enMove = fabsf(en) > 0.05f;
            Serial.printf("[TURN] probe: lenh=%+.0f gyro=%+.3f rad enc=%+.3f rad (turnSign=%+.0f gyroSign=%+.0f)\n",
                          c, gy, en, s_turnSign, drive_gyro_sign_runtime());
            if (fabsf(s_probeCmd) >= 0.2f) {
                if (gyMove && gy * c > 0) {
                    // gyro thuan chieu lenh: binh thuong
                } else if (gyMove && enMove && en * c > 0 && !s_flippedGyro) {
                    s_flippedGyro = true;
                    drive_flip_gyro_sign();
                    Serial.println("[TURN] GYRO NGUOC DAU so voi encoder -> da dao dau gyro luc chay. Sua config.h: MPU_GYRO_Z_SIGN = -MPU_GYRO_Z_SIGN");
                    start_phase(s_nav); return;
                } else if (enMove && en * c < 0 && !s_flippedMotor && (gyMove ? gy * c < 0 : true)) {
                    s_flippedMotor = true;
                    s_turnSign = -s_turnSign;
                    Serial.println("[TURN] DONG CO QUAY NGUOC lenh (gyro va encoder deu bao nguoc) -> da dao chieu quay. Sua config.h: TURN_DIR_SIGN = -TURN_DIR_SIGN");
                    start_phase(s_nav); return;
                } else if (!gyMove && enMove && en * c > 0) {
                    drive_disable_gyro();
                    Serial.println("[TURN] GYRO DONG BANG (khong doi goc) -> chuyen sang dinh huong bang encoder");
                } else if (gyMove || enMove) {
                    Serial.println("[TURN] LOI 8: gyro/encoder/lenh khong thong nhat, khong the tu sua");
                    fail(8); return;
                }
            }
        }
        if (nowMs - s_turnPrintMs >= 250) {
            s_turnPrintMs = nowMs;
            float gy = 0, en = 0; drive_probe_get(&gy, &en);
            Serial.printf("[TURN] tgt=%.1f cur=%.1f err=%.1f dir=%+.0f pwm=%.0f gyroAcc=%+.2f encAcc=%+.2f\n",
                          targetHeading * 57.2958f, curHeading * 57.2958f, err * 57.2958f, dir, pwm, gy, en);
        }
        nav_drive_set(dir * s_turnSign * pwm, -dir * s_turnSign * pwm);
        return;
    }

    if (s_nav == NAV_LINE_SEEK) {
        const uint32_t nowSeekMs = millis();
        if (s_settling) {
            nav_drive_stop();
            if (nowSeekMs < s_settleUntil) return;
            bool seekOk = false;
            const uint8_t st = refresh_current_line_state(s_turnNodeKind, s_seekTargetHeading, &seekOk);
            char bitsStr[6];
            pid_format_line_bits(st & LINE_STATE_BITS_MASK, bitsStr);
            Serial.printf("[LINE_SEEK] KET THUC: heading=%.1fdeg bits=%s verified=%d\n",
                          curHeading * 57.2958f, bitsStr, seekOk ? 1 : 0);
            if (s_seekReturnPhase == NAV_IDLE) finish_waypoint();
            else start_phase(NAV_DRIVE);
            return;
        }

        bool cOk = false;
        const uint8_t bits5 = pid_line_read_bits(&cOk);
        const uint8_t core3 = (uint8_t)((bits5 >> 1) & 0x07U);
        const bool caughtCoreBlack = (core3 != 0x07U) &&
                                     pid_verify_node_line_bits(s_turnNodeKind, s_seekTargetHeading, bits5);
        const float sweptRad = fabsf(wrap_angle_rad(curHeading - s_seekOriginHeading));
        if (caughtCoreBlack || sweptRad >= LINE_SEEK_MAX_RAD || (nowSeekMs - s_seekStartMs >= LINE_SEEK_TIMEOUT_MS)) {
            nav_drive_stop();
            s_settling = true;
            s_settleUntil = nowSeekMs + LINE_VERIFY_SETTLE_MS;
            return;
        }
        nav_drive_set(s_seekDir * s_turnSign * (float)LINE_SEEK_PWM,
                      -s_seekDir * s_turnSign * (float)LINE_SEEK_PWM);
        return;
    }

    const float legTraveledMm = nav_leg_traveled_mm();
    // 1. Chan cung an toan chong lao khoi ban co khi Encoder vuot qua leg_target_mm + 30 mm
    if (s_legTargetMm > 1.0f && legTraveledMm >= s_legTargetMm + DRIVE_OVERSHOOT_GUARD_MM) {
        nav_drive_stop();
        Serial.printf("[DIAG] NAV_DRIVE STOP_BY_OVERSHOOT_GUARD: target=%.1fmm traveled=%.1fmm pose=(%.0f,%.0f)\n",
                      s_legTargetMm, legTraveledMm, g_pose.x_mm, g_pose.y_mm);
        fail(ERROR_CODE_OVERSHOOT);
        return;
    }

    // 2. Phat hien tam nut giao bang 5 mat TCRT5000L khi da vao vung lan can dich (>= leg_target_mm - 75 mm)
    uint8_t activeEyes = 0;
    const bool intersectionArmed = (s_legTargetMm >= 150.0f) &&
                                   (legTraveledMm >= s_legTargetMm - INTERSECTION_ARM_BEFORE_GOAL_MM);
    const bool hitIntersection = intersectionArmed && pid_line_is_intersection(&activeEyes);

    const float along = dx * cosf(curHeading) + dy * sinf(curHeading);
    const bool hitEncoder = (dist <= DRIVE_TOL_MM) || (along <= 0.0f) ||
                            (s_legTargetMm > 1.0f && legTraveledMm >= s_legTargetMm);
    if (hitIntersection || hitEncoder) {
        nav_drive_stop();
        if (!s_settling) {
            if (hitIntersection) {
                s_driveStopReason = "STOP_BY_LINE_CROSS";
                drive_set_position(s_goalX, s_goalY);
            } else {
                s_driveStopReason = "STOP_BY_ENCODER";
            }
            s_settling = true;
            s_settleUntil = millis() + SETTLE_MS;
            return;
        }
        if (millis() < s_settleUntil) return;
        Serial.printf("[DIAG] NAV_DRIVE %s: target=%.1fmm traveled=%.1fmm eyes=%u pose=(%.0f,%.0f)\n",
                      s_driveStopReason, s_legTargetMm, legTraveledMm,
                      (unsigned)activeEyes, g_pose.x_mm, g_pose.y_mm);
        const bool isLastWp = (s_wpIndex + 1 >= s_wpCount);
        if (isLastWp && fabsf(wrap_angle_rad(s_goalHeading - curHeading)) > TURN_TOL_RAD * 1.5f) {
            start_phase(NAV_FINAL_TURN);
        } else {
            finish_waypoint();
        }
        return;
    }
    s_settling = false;

    float base = fminf((float)s_speed, (float)MAX_DRIVE_PWM);
    if (dist < SLOW_ZONE_MM) base = fmaxf((float)MIN_DRIVE_PWM, base * dist / SLOW_ZONE_MM);
    base = clampf(base, MIN_DRIVE_PWM, MAX_DRIVE_PWM);

    float steer;
    float lineErr;
    uint16_t lineSum = 0;
    const bool allowLineFollow = (s_legTargetMm <= 1.0f) ||
                                 (legTraveledMm < s_legTargetMm - LINE_FOLLOW_CUTOFF_BEFORE_GOAL_MM);
    if (allowLineFollow && pid_line_read_error(&lineErr, &lineSum)) {
        steer = pid_line_output(lineErr);
    } else {
        steer = KP_STEER * err;
        pid_reset_line_tracking();
    }
    steer = clampf(steer, -STEER_LIMIT_PWM, STEER_LIMIT_PWM);
    nav_drive_set(base + steer, base - steer);
}

// -------------------------------------------------------------
// setup: khởi tạo LED, cảm biến line, [THÊM] nạp dữ liệu học line, drive (gồm hiệu chỉnh gyro
//        - giữ xe đứng yên!), ESP-NOW; rồi báo IDLE về Coordinator.
// -------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(200);
    s_identityValid = comms_resolve_robot_id();
    led_init();
    pid_init();
    if (!s_identityValid) {
        pinMode(PIN_DRV_EEP, OUTPUT);
        digitalWrite(PIN_DRV_EEP, LOW);
        led_set(255, 0, 0, 200);
        Serial.println("[INIT] MAC chua co trong common/robot_macs.h; driver bi khoa, van cho phep hoc line.");
        while (true) {
            pid_update(true);
            led_update();
            delay(5);
        }
    }
    Serial.printf("\n=== XE %u khoi dong ===\n", g_robotId);
    drive_init();          // gồm cả hiệu chỉnh gyro (giữ xe đứng yên lúc bật nguồn!)
    s_commsReady = comms_init();
    Serial.printf("[INIT] xe=%u huong ban dau=%.0f deg, gyro=%s\n", g_robotId, INITIAL_HEADING_RAD * 57.2958f,
                  drive_gyro_ok() ? "OK" : "KHONG");
    if (!s_commsReady) {
        digitalWrite(PIN_DRV_EEP, LOW);
        Serial.println("[INIT] ESP-NOW khong san sang; driver khoa, kiem tra log va reset xe.");
    } else {
        comms_send_status(ROBOT_STATUS_IDLE, 0, 0, 0);
    }
}

// -------------------------------------------------------------
// loop (~200Hz): cap nhat pose, xu ly lenh, dieu khien, heartbeat va service ESP-NOW.
// -------------------------------------------------------------
void loop() {
    drive_update();                       // cập nhật g_pose từ encoder + gyro
    if (!s_commsReady) {
        drive_stop();
        led_update();
        delay(100);
        return;
    }

    RxFrame f;
    while (comms_poll(&f)) {
        handle_frame(&f);                 // waypoint moi khi dang chay se bi tu choi
    }
    pid_update(s_nav == NAV_IDLE && !s_piControlActive && !s_estopActive);
    run_nav();

    const uint32_t nowLoop = millis();
    // Telemetry dinh ky 150ms (best-effort, khong retry) trong suot qua trinh chay NAV_TURN / NAV_DRIVE / NAV_FINAL_TURN
    if (s_nav != NAV_IDLE && (nowLoop - s_lastMovingTelemetry >= MOVING_TELEMETRY_MS)) {
        s_lastMovingTelemetry = nowLoop;
        bool cOk = false;
        const uint8_t liveBits = pid_line_read_bits(&cOk);
        const BoardNodeKind liveKind = pid_classify_board_node(g_pose.x_mm, g_pose.y_mm);
        const bool liveVer = pid_verify_node_line_bits(liveKind, get_robot_heading_rad(), liveBits);
        comms_set_line_state((uint8_t)((liveBits & LINE_STATE_BITS_MASK) |
                                       (cOk ? LINE_STATE_CONTRAST_OK : 0U) |
                                       (liveVer ? LINE_STATE_VERIFIED : 0U)));
        comms_send_moving_best_effort(s_moveId, s_wpIndex, drive_gyro_ok() ? 0 : 5);
    }

    if (nowLoop - s_lastHeartbeat > HEARTBEAT_MS) {
        s_lastHeartbeat = nowLoop;
        if (s_nav == NAV_IDLE) {
            bool idleOk = false;
            refresh_current_line_state(pid_classify_board_node(g_pose.x_mm, g_pose.y_mm),
                                       get_robot_heading_rad(), &idleOk);
            comms_send_status(ROBOT_STATUS_IDLE, s_moveId, s_wpIndex, drive_gyro_ok() ? 0 : 5);
        }
    }
    led_update();
    comms_service();
    delay(5);   // ~200Hz
}
