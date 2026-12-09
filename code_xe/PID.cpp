#include "espnow_protocol.h"
#include "PID.h"
#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include "config.h"
#include "drive.h"
#include "led.h"

static bool s_navigationIdle = true;

// ---------------- Trạng thái PID ----------------
static float    s_lineIntegral = 0, s_linePrevError = 0;  // PID bám line
static float    s_turnIntegral = 0, s_turnPrevError = 0;  // PID quay tại chỗ
static uint32_t s_lastTurnPidUs = 0, s_lastLinePidUs = 0;                          // mốc thời gian để tính dt
static bool     s_turnPidFirst = true, s_linePidFirst = true;                        // mẫu đầu: bỏ thành phần D (tránh "derivative kick")

// Kẹp giá trị v vào [lo, hi]. PHẢI khai báo trước các hàm dùng nó.
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// =============================================================
// [THÊM HỌC LINE] Khối học line
// Thứ tự cảm biến giữ nguyên như cũ: PIN_LINE_1..5 = GPIO 36, 39, 34, 35, 32
// -> cảm biến số 3 (GIỮA, trọng số 0) = GPIO34.
// =============================================================
static bool s_learning = false;                           // đang trong chế độ học

#if USE_LINE_FOLLOW

#ifndef LINE_LEARN_MS
#define LINE_LEARN_MS        10000   // thời gian học tối đa (ms)
#endif
#ifndef LINE_LEARN_MIN_RANGE
#define LINE_LEARN_MIN_RANGE 400     // chênh lệch ADC tối thiểu (trắng vs đen) để coi 1 mắt học hợp lệ
#endif
#ifndef LINE_LEARN_ACTIVE
#define LINE_LEARN_ACTIVE    0.5f    // mức chuẩn hoá (0=trắng,1=đen) từ đó coi là "thấy line"
#endif

static const uint8_t LINE_PINS_CAL[5] = {PIN_LINE_1, PIN_LINE_2, PIN_LINE_3, PIN_LINE_4, PIN_LINE_5};

static bool     s_lineCal = false;                        // đã có dữ liệu học hợp lệ
static uint16_t s_calWhite[5] = {0};                      // ADC khi mắt nằm trên nền trắng
static uint16_t s_calBlack[5] = {0};                      // ADC khi mắt nằm trên line đen
static uint16_t s_learnMin[5], s_learnMax[5];             // min/max ghi nhận trong lúc học
static uint32_t s_learnStart = 0;
static uint32_t s_ledOffAt = 0;                           // thời điểm tắt LED IO2 báo "học xong" (0 = không hẹn)

// ---- LED xanh trạng thái (IO2): dùng để báo quá trình học, không ảnh hưởng dải WS2812B (IO23) ----
#ifndef PIN_LED_STATUS
#define PIN_LED_STATUS         2     // LED xanh trên board
#endif
#ifndef LED_STATUS_ACTIVE_HIGH
#define LED_STATUS_ACTIVE_HIGH 1     // 1: HIGH = sáng; 0: LOW = sáng
#endif
static bool     s_statusOn = false;
static bool     s_statusBlink = false;                    // đang nháy nhanh (chế độ học)
static uint32_t s_statusBlinkMs = 0;

static void status_led(bool on) {
    s_statusOn = on;
    digitalWrite(PIN_LED_STATUS, (on == (LED_STATUS_ACTIVE_HIGH != 0)) ? HIGH : LOW);
}
static void status_led_init(void) {
    pinMode(PIN_LED_STATUS, OUTPUT);
    status_led(false);
}

static void line_run_stop(void);      // khai báo trước (định nghĩa ở khối chạy bám line bên dưới)

// line_cal_save: lưu dữ liệu học vào NVS.
static void line_cal_save(void) {
    Preferences pr;
    if (!pr.begin("linecal", false)) { Serial.println("[LEARN] Khong mo duoc NVS de luu"); return; }
    pr.putBytes("white", s_calWhite, sizeof(s_calWhite));
    pr.putBytes("black", s_calBlack, sizeof(s_calBlack));
    pr.putBool("ok", true);
    pr.end();
}

// line_cal_load: nạp dữ liệu học từ NVS (gọi trong setup). Không có -> dùng ngưỡng cố định.
static void line_cal_load(void) {
    Preferences pr;
    s_lineCal = false;
    if (!pr.begin("linecal", true)) { Serial.println("[LEARN] Chua co du lieu hoc -> dung LINE_THRESHOLD"); return; }
    if (pr.getBool("ok", false) &&
        pr.getBytes("white", s_calWhite, sizeof(s_calWhite)) == sizeof(s_calWhite) &&
        pr.getBytes("black", s_calBlack, sizeof(s_calBlack)) == sizeof(s_calBlack)) {
        s_lineCal = true;
        Serial.print("[LEARN] Da nap du lieu hoc. Trang:");
        for (uint8_t i = 0; i < 5; i++) { Serial.print(' '); Serial.print(s_calWhite[i]); }
        Serial.print(" | Den:");
        for (uint8_t i = 0; i < 5; i++) { Serial.print(' '); Serial.print(s_calBlack[i]); }
        Serial.println();
    } else {
        Serial.println("[LEARN] Chua co du lieu hoc -> dung LINE_THRESHOLD");
    }
    pr.end();
}

// line_cal_clear: xoá dữ liệu học (lệnh 'X').
static void line_cal_clear(void) {
    Preferences pr;
    if (pr.begin("linecal", false)) { pr.clear(); pr.end(); }
    s_lineCal = false;
    Serial.println("[LEARN] Da xoa du lieu hoc -> dung LINE_THRESHOLD");
}

// line_level: chuẩn hoá giá trị ADC của mắt i về mức "độ đen" 0..4095.
//   n = (raw - trắng) / (đen - trắng): đúng cả khi đen có ADC cao hoặc thấp hơn trắng.
//   Dưới ngưỡng LINE_LEARN_ACTIVE -> 0 (không thấy line), giống cách gate "active" cũ.
static uint32_t line_level(uint8_t i, uint32_t raw) {
    float w = (float)s_calWhite[i], b = (float)s_calBlack[i];
    float n = clampf(((float)raw - w) / (b - w), 0.0f, 1.0f);
    if (n < LINE_LEARN_ACTIVE) return 0;
    return (uint32_t)(n * 4095.0f);
}

// line_learn_begin: vào chế độ học. Chỉ cho phép khi xe đang đứng yên (NAV_IDLE).
static void line_learn_begin(void) {
    if (!s_navigationIdle) { Serial.println("[LEARN] Xe dang chay, khong the hoc"); return; }
    line_run_stop();                       // nếu đang chạy bám line thì dừng trước
    drive_stop();
    for (uint8_t i = 0; i < 5; i++) { s_learnMin[i] = 4095; s_learnMax[i] = 0; }
    s_learnStart = millis();
    s_learning = true;
    s_ledOffAt = 0;
    s_statusBlink = true; s_statusBlinkMs = millis();   // LED IO2 nháy nhanh: đang học
    Serial.printf("[LEARN] BAT DAU (%d ms). Dung TAY day xe luot ngang qua line den, ca 5 mat deu phai qua trang va den. Nhan lai nut IO4 (hoac go 'L') de ket thuc.\n",
                  (int)LINE_LEARN_MS);
}

// line_learn_cancel: huỷ học, bỏ dữ liệu đang ghi (dùng khi có waypoint mới tới).
static void line_learn_cancel(void) {
    if (!s_learning) return;
    s_learning = false;
    s_statusBlink = false; status_led(false);
    Serial.println("[LEARN] Huy hoc (co lenh di chuyen)");
}

// line_learn_finish: kết thúc học, kiểm tra từng mắt, lưu nếu hợp lệ.
//   Với LINE_DARK_HIGH: đen = giá trị lớn nhất, trắng = nhỏ nhất (ngược lại nếu không).
static void line_learn_finish(void) {
    s_learning = false;
    s_statusBlink = false; status_led(false);
    bool ok = true;
    for (uint8_t i = 0; i < 5; i++) {
        uint16_t lo = s_learnMin[i], hi = s_learnMax[i];
        Serial.printf("[LEARN] Mat %u (GPIO%u): min=%u max=%u\n", i + 1, LINE_PINS_CAL[i], lo, hi);
        if (hi <= lo || (hi - lo) < LINE_LEARN_MIN_RANGE) {
            Serial.printf("[LEARN] LOI: mat %u chua thay du trang/den (chenh %d < %d)\n",
                          i + 1, (int)hi - (int)lo, (int)LINE_LEARN_MIN_RANGE);
            ok = false;
        }
    }
    if (!ok) { Serial.println("[LEARN] Hoc that bai, giu du lieu cu. Thu lai."); led_flash_error(); return; }
    for (uint8_t i = 0; i < 5; i++) {
        s_calBlack[i] = LINE_DARK_HIGH ? s_learnMax[i] : s_learnMin[i];
        s_calWhite[i] = LINE_DARK_HIGH ? s_learnMin[i] : s_learnMax[i];
    }
    s_lineCal = true;
    line_cal_save();
    Serial.println("[LEARN] Hoc XONG, da luu vao NVS.");
    status_led(true);                       // LED IO2 sáng: học xong
    s_ledOffAt = millis() + 1500;           // tự tắt sau 1.5s (xử lý trong line_learn_update)
}

// line_learn_update: gọi mỗi vòng loop(). Khi đang học: lấy mẫu 5 mắt, cập nhật min/max,
// tự kết thúc khi hết LINE_LEARN_MS.
static void line_learn_update(void) {
    if (s_ledOffAt && (int32_t)(millis() - s_ledOffAt) >= 0) { s_ledOffAt = 0; status_led(false); }
    if (s_statusBlink && millis() - s_statusBlinkMs >= 125) { s_statusBlinkMs = millis(); status_led(!s_statusOn); }
    if (!s_learning) return;
    for (uint8_t i = 0; i < 5; i++) {
        uint16_t raw = (uint16_t)analogRead(LINE_PINS_CAL[i]);
        if (raw < s_learnMin[i]) s_learnMin[i] = raw;
        if (raw > s_learnMax[i]) s_learnMax[i] = raw;
    }
    if (millis() - s_learnStart > LINE_LEARN_MS) {
        Serial.println("[LEARN] Het thoi gian.");
        line_learn_finish();
    }
}

bool pid_line_read_error(float *error, uint16_t *sumOut);   // khai báo trước để dùng trong 'P'

// line_debug_print: in giá trị thô, mức chuẩn hoá và sai số (lệnh 'P').
//   Kiểm tra chiều: đặt line lệch về phía mắt 1 (GPIO36) -> error phải ÂM; về phía mắt 5 (GPIO32) -> DƯƠNG.
static void line_debug_print(void) {
    Serial.print("[LINE] raw:");
    for (uint8_t i = 0; i < 5; i++) { Serial.print(' '); Serial.print(analogRead(LINE_PINS_CAL[i])); }
    if (s_lineCal) {
        Serial.print(" | level:");
        for (uint8_t i = 0; i < 5; i++) { Serial.print(' '); Serial.print(line_level(i, analogRead(LINE_PINS_CAL[i]))); }
    }
    float e = 0; uint16_t s = 0;
    bool seen = pid_line_read_error(&e, &s);
    Serial.printf(" | cal=%s thay_line=%s error=%.2f\n", s_lineCal ? "CO" : "KHONG", seen ? "CO" : "KHONG", e);
}

// =============================================================
// [THÊM CHẠY BÁM LINE] Chế độ xe chạy bám line đen (nút IO13). KHÔNG dùng waypoint/gyro/odometry.
//   PID phi tuyến (mềm ở tâm line, gắt ở biên cua) + tự giảm BASE_PWM khi vào cua.
//   bánh trái = dynamic_base + steer, bánh phải = dynamic_base - steer
// =============================================================
#ifndef PIN_BTN_RUN
#define PIN_BTN_RUN           13      // nút lệnh chạy: IO13
#endif
#ifndef LINE_RUN_BASE_PWM
#define LINE_RUN_BASE_PWM     80      // tốc độ cơ sở khi đi thẳng
#endif
#ifndef LINE_RUN_MIN_BASE
#define LINE_RUN_MIN_BASE     52      // tốc độ cơ sở tối thiểu khi vào cua gắt
#endif
#ifndef LINE_RUN_KP
#define LINE_RUN_KP           112.0f
#endif
#ifndef LINE_RUN_KI
#define LINE_RUN_KI           0.0f
#endif
#ifndef LINE_RUN_KD
#define LINE_RUN_KD           0.85f
#endif
#ifndef LINE_RUN_P_CENTER
#define LINE_RUN_P_CENTER     0.32f   // độ mềm vùng tâm (0.25..0.45): càng nhỏ đi thẳng càng êm
#endif
#ifndef LINE_RUN_STEER_LIMIT
#define LINE_RUN_STEER_LIMIT  170.0f  // |steer| tối đa (đơn vị PWM)
#endif
#ifndef LINE_RUN_I_LIMIT
#define LINE_RUN_I_LIMIT      LINE_PID_I_LIMIT       // chặn tích phân (anti-windup)
#endif
#ifndef LINE_RUN_DEADBAND
#define LINE_RUN_DEADBAND     0.02f                  // |lineErr| nhỏ hơn mức này coi như 0
#endif
#ifndef LINE_RUN_LOST_MS
#define LINE_RUN_LOST_MS      300                    // mất line quá thời gian này thì dừng
#endif
#ifndef LINE_RUN_TIMEOUT_MS
#define LINE_RUN_TIMEOUT_MS   15000                  // tự dừng sau thời gian này (0 = không giới hạn)
#endif
#ifndef LINE_RUN_DIR
#define LINE_RUN_DIR          1                      // đặt -1 nếu xe bẻ lái NGƯỢC (chạy xa khỏi line)
#endif

struct LineRunState {
    bool first = true;
    bool lost = false;
    bool stopped = false;
    float integral = 0, previous = 0, lastSteer = 0;
    uint32_t lastUs = 0, lostMs = 0, printMs = 0;
};
static bool s_run = false;
static uint32_t s_runStart = 0;
static LineRunState s_localLine, s_serverLine;

// line_run_base: tốc độ cơ sở tối đa khi đi thẳng sau khi kẹp.
static float line_run_base(void) {
    return clampf((float)LINE_RUN_BASE_PWM, (float)MIN_DRIVE_PWM, (float)MAX_DRIVE_PWM);
}

// line_run_stop: thoát chế độ chạy bám line, dừng động cơ.
static void line_run_stop(void) {
    if (!s_run) return;
    s_run = false;
    drive_stop();
    status_led(false);
    Serial.println("[RUN] DUNG");
}

// line_run_start: vào chế độ chạy bám line. Chỉ khi xe đứng yên, không đang học, và đang thấy line.
static void line_run_start(void) {
    if (!s_navigationIdle) { Serial.println("[RUN] Xe dang chay waypoint, khong the chay bam line"); return; }
    if (s_learning)        { Serial.println("[RUN] Dang hoc line, khong the chay"); return; }
    float e = 0; uint16_t sum = 0;
    if (!pid_line_read_error(&e, &sum)) {
        Serial.println("[RUN] Khong thay line duoi cam bien -> dat xe len line roi nhan lai (kiem tra bang 'P')");
        return;
    }
    if (!s_lineCal) Serial.println("[RUN] CANH BAO: chua hoc line, dang dung LINE_THRESHOLD co dinh");
    drive_stop();
    s_localLine = {};
    s_localLine.lastUs = micros();
    s_runStart = millis();
    s_ledOffAt = 0;                         // không để hẹn giờ tắt LED của lần học trước tắt nhầm
    s_run = true;
    status_led(true);                       // LED IO2 sáng liên tục: đang chạy
    Serial.printf("[RUN] BAT DAU base=%.0f..%.0f Kp=%.2f Ki=%.2f Kd=%.2f limit=%.0f (nhan IO13 de dung)\n",
                  (double)LINE_RUN_MIN_BASE, line_run_base(), (double)LINE_RUN_KP,
                  (double)LINE_RUN_KI, (double)LINE_RUN_KD, (double)LINE_RUN_STEER_LIMIT);
}

static float line_run_steer(float error, float dt, float &integral, float &previous, bool &first) {
    if (fabsf(error) < LINE_RUN_DEADBAND) error = 0;
    const float weight = LINE_RUN_P_CENTER + (1.0f - LINE_RUN_P_CENTER) * fabsf(error);
    integral = clampf(integral + error * dt, -(float)LINE_RUN_I_LIMIT, (float)LINE_RUN_I_LIMIT);
    const float derivative = first ? 0.0f : (error - previous) / dt;
    first = false;
    previous = error;
    return LINE_RUN_DIR * (LINE_RUN_KP * error * weight + LINE_RUN_KI * integral + LINE_RUN_KD * derivative);
}

// Shared steering and line-loss behavior for the local run and web control.
static uint8_t line_run_step(LineRunState &state, float &left, float &right, bool print) {
    left = right = 0;
    if (state.stopped) return 0;
    const float maxBase = line_run_base();
    const float minBase = clampf((float)LINE_RUN_MIN_BASE, (float)MIN_DRIVE_PWM, maxBase);
    float error = 0;
    uint16_t sum = 0;
    const uint32_t now = millis();
    if (!pid_line_read_error(&error, &sum)) {
        if (!state.lost) {
            state.lost = true;
            state.lostMs = now;
        }
        if (now - state.lostMs > (uint32_t)LINE_RUN_LOST_MS) {
            state.stopped = true;
            return 0;
        }
        float rescueSteer = state.lastSteer;
        if (fabsf(state.previous) > 0.25f) {
            const float dir = state.previous > 0.0f ? 1.0f : -1.0f;
            rescueSteer = LINE_RUN_DIR * dir * (float)LINE_RUN_STEER_LIMIT;
        }
        left = minBase + rescueSteer;
        right = minBase - rescueSteer;
        return 1;
    }
    state.lost = false;

    const uint32_t nowUs = micros();
    const float dt = state.lastUs ? (nowUs - state.lastUs) * 1e-6f : 0.005f;
    state.lastUs = nowUs;
    if (fabsf(error) < LINE_RUN_DEADBAND) error = 0;
    const float steer = clampf(
        line_run_steer(error, clampf(dt, 0.001f, 0.05f), state.integral, state.previous, state.first),
        -(float)LINE_RUN_STEER_LIMIT, (float)LINE_RUN_STEER_LIMIT);
    state.lastSteer = steer;
    const float base = maxBase - (maxBase - minBase) * fabsf(error);
    left = base + steer;
    right = base - steer;
    if (print && now - state.printMs >= 200) {
        state.printMs = now;
        Serial.printf("[RUN] err=%.2f base=%.0f steer=%.0f L=%.0f R=%.0f sum=%u\n",
                      error, base, steer, left, right, sum);
    }
    return 2;
}

void pid_reset_server_line(void) {
    s_serverLine = {};
}

uint8_t pid_server_line_step(float &left, float &right) {
    return line_run_step(s_serverLine, left, right, false);
}

static void line_run_update(void) {
    if (!s_run) return;
    if (LINE_RUN_TIMEOUT_MS && millis() - s_runStart > (uint32_t)LINE_RUN_TIMEOUT_MS) {
        Serial.println("[RUN] Het thoi gian chay thu");
        line_run_stop();
        return;
    }
    float left, right;
    if (!line_run_step(s_localLine, left, right, true)) {
        Serial.println("[RUN] MAT LINE -> dung");
        line_run_stop();
        return;
    }
    drive_set(left, right);
}

// line_motor_test: lệnh Serial 'M' - cho cả hai bánh chạy TIẾN ở tốc độ cơ sở 0.5s để kiểm tra động cơ.
// Dùng khi nghi ngờ lỗi phần cứng/driver: nhấc xe lên hoặc đặt nơi an toàn trước khi gõ.
static void line_motor_test(void) {
    if (!s_navigationIdle || s_run || s_learning) { Serial.println("[MOTOR] Xe dang ban, bo qua"); return; }
    float base = line_run_base();
    Serial.printf("[MOTOR] Test tien 0.5s, PWM=%.0f\n", base);
    drive_set(base, base);
    uint32_t t = millis();
    while (millis() - t < 500) { drive_update(); delay(5); }
    drive_stop();
    Serial.println("[MOTOR] Xong");
}

// ---- Nút nhấn học line (GPIO4) ----
#ifndef PIN_BTN_LEARN
#define PIN_BTN_LEARN    4     // nút học line: IO4 (không phải chân strapping)
#endif
#ifndef BTN_ACTIVE_LOW
#define BTN_ACTIVE_LOW   1     // 1: nhấn = nối GND (dùng pull-up nội); 0: nhấn = mức HIGH
#endif
#ifndef BTN_DEBOUNCE_MS
#define BTN_DEBOUNCE_MS  40
#endif

static bool     s_btnRaw = false, s_btnStable = false;
static uint32_t s_btnChangeMs = 0;

static bool learn_btn_pressed(void) {
    return digitalRead(PIN_BTN_LEARN) == (BTN_ACTIVE_LOW ? LOW : HIGH);
}

// line_learn_button_init: cấu hình chân nút. Trạng thái ban đầu lấy luôn
// (giữ nút lúc cấp nguồn sẽ KHÔNG tự kích hoạt học).
static void line_learn_button_init(void) {
    status_led_init();                         // LED xanh IO2
    pinMode(PIN_BTN_LEARN, BTN_ACTIVE_LOW ? INPUT_PULLUP : INPUT_PULLDOWN);
    s_btnRaw = s_btnStable = learn_btn_pressed();
    s_btnChangeMs = millis();
}

// line_learn_button_poll: chống dội 40ms, mỗi lần nhấn xuống: đang học -> kết thúc, chưa học -> bắt đầu.
static void line_learn_button_poll(void) {
    bool now = learn_btn_pressed();
    if (now != s_btnRaw) { s_btnRaw = now; s_btnChangeMs = millis(); }
    if (s_btnRaw != s_btnStable && millis() - s_btnChangeMs >= BTN_DEBOUNCE_MS) {
        s_btnStable = s_btnRaw;
        if (s_btnStable) {
            Serial.println("[BTN] IO4 nhan");
            line_run_stop();
            if (s_learning) line_learn_finish(); else line_learn_begin();
        }
    }
}

// ---- Nút nhấn chạy bám line (GPIO13) ----
static bool     s_btn2Raw = false, s_btn2Stable = false;
static uint32_t s_btn2ChangeMs = 0;

static bool run_btn_pressed(void) {
    return digitalRead(PIN_BTN_RUN) == (BTN_ACTIVE_LOW ? LOW : HIGH);
}

static void line_run_button_init(void) {
    pinMode(PIN_BTN_RUN, BTN_ACTIVE_LOW ? INPUT_PULLUP : INPUT_PULLDOWN);
    s_btn2Raw = s_btn2Stable = run_btn_pressed();
    s_btn2ChangeMs = millis();
}

// line_run_button_poll: chống dội, mỗi lần nhấn xuống: đang chạy -> dừng, chưa chạy -> bắt đầu chạy.
static void line_run_button_poll(void) {
    bool now = run_btn_pressed();
    if (now != s_btn2Raw) { s_btn2Raw = now; s_btn2ChangeMs = millis(); }
    if (s_btn2Raw != s_btn2Stable && millis() - s_btn2ChangeMs >= BTN_DEBOUNCE_MS) {
        s_btn2Stable = s_btn2Raw;
        if (s_btn2Stable) {
            Serial.println("[BTN] IO13 nhan");
            if (s_run) line_run_stop(); else line_run_start();
        }
    }
}

// line_learn_serial: đọc lệnh Serial 'L' / 'P' / 'X' / 'R' / 'M'.
static void line_learn_serial(void) {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'L' || c == 'l') { if (s_learning) line_learn_finish(); else line_learn_begin(); }
        else if (c == 'P' || c == 'p') line_debug_print();
        else if (c == 'X' || c == 'x') line_cal_clear();
        else if (c == 'R' || c == 'r') { if (s_run) line_run_stop(); else line_run_start(); }
        else if (c == 'M' || c == 'm') line_motor_test();
    }
}

void pid_set_line_run(bool enabled) {
    if (enabled) line_run_start(); else line_run_stop();
}

void pid_set_status_led(bool enabled) {
    s_ledOffAt = 0;
    s_statusBlink = false;
    status_led(enabled);
}

#else   // !USE_LINE_FOLLOW: bỏ trống để không ảnh hưởng biên dịch
void pid_reset_server_line(void) {}
uint8_t pid_server_line_step(float &left, float &right) { left = right = 0; return 0; }
static void line_cal_load(void) {}
static void line_learn_cancel(void) {}
static void line_learn_update(void) {}
static void line_learn_serial(void) {}
static void line_learn_button_init(void) {}
static void line_learn_button_poll(void) {}
static void line_run_stop(void) {}
void pid_set_line_run(bool enabled) { (void)enabled; }
void pid_set_status_led(bool enabled) { (void)enabled; }
static void line_run_update(void) {}
static void line_run_button_init(void) {}
static void line_run_button_poll(void) {}
#endif
// =============================================================
// [HẾT KHỐI HỌC LINE]

// pid_reset: xoá tích phân + sai số trước đó, đặt lại mốc thời gian.
// -------------------------------------------------------------
void pid_reset_navigation(void) {
    s_lineIntegral = s_linePrevError = 0;
    s_turnIntegral = s_turnPrevError = 0;
    s_lastTurnPidUs = s_lastLinePidUs = micros();
    s_turnPidFirst = s_linePidFirst = true;
}

// -------------------------------------------------------------
// line_sensors_init: cấu hình ADC 12-bit, suy hao 11dB cho 5 cảm biến TCRT5000. (GIỮ NGUYÊN)
// -------------------------------------------------------------
static void line_sensors_init(void) {
#if USE_LINE_FOLLOW
    analogReadResolution(12);
    const uint8_t pins[] = {PIN_LINE_1, PIN_LINE_2, PIN_LINE_3, PIN_LINE_4, PIN_LINE_5};
    for (uint8_t i = 0; i < 5; i++) {
        pinMode(pins[i], INPUT);
        analogSetPinAttenuation(pins[i], ADC_11db);
    }
    Serial.println("[LINE] 5 TCRT5000: GPIO36/39/34/35/32");
#endif
}

// -------------------------------------------------------------
// line_read_error: đọc 5 cảm biến, tính sai số lệch line.
//   [SỬA] Nếu đã học line (s_lineCal): mức mỗi mắt lấy từ line_level() (chuẩn hoá theo trắng/đen đã học).
//         Nếu chưa học: dùng ngưỡng cố định LINE_THRESHOLD như cũ.
//   Phần còn lại (trọng số, công thức vị trí, kẹp error [-1,+1]) GIỮ NGUYÊN.
//   error > 0: line lệch về bên PHẢI (mắt 5) -> xe cần rẽ phải.
// Trả về false nếu mất line (tổng mức < 100) hoặc tắt USE_LINE_FOLLOW.
// -------------------------------------------------------------
bool pid_line_read_error(float *error, uint16_t *sumOut) {
#if !USE_LINE_FOLLOW
    (void)error; (void)sumOut;
    return false;
#else
    const uint8_t pins[] = {PIN_LINE_1, PIN_LINE_2, PIN_LINE_3, PIN_LINE_4, PIN_LINE_5};
    const float weights[] = {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f};
    uint32_t weighted = 0, sum = 0;

    for (uint8_t i = 0; i < 5; i++) {
        uint32_t raw = analogRead(pins[i]);
        uint32_t level;
        if (s_lineCal) {                                         // [SỬA] dùng dữ liệu đã học
            level = line_level(i, raw);
        } else {                                                 // cách cũ: ngưỡng cố định
            bool active = LINE_DARK_HIGH ? (raw >= LINE_THRESHOLD) : (raw <= LINE_THRESHOLD);
            level = active ? (uint32_t)(LINE_DARK_HIGH ? raw : (4095 - raw)) : 0;
        }
        weighted += (uint32_t)((weights[i] + 2.0f) * level);   // dời trọng số về 0..4 để dùng số nguyên
        sum += level;
    }
    if (sumOut) *sumOut = (uint16_t)clampf(sum / 5.0f, 0, 65535);
    if (sum < 100) return false;                               // không thấy line

    float position = ((float)weighted / (float)sum) - 2.0f;    // trả về -2..+2
    *error = clampf(position / 2.0f, -1.0f, 1.0f);
    return true;
#endif
}

bool pid_line_is_intersection(uint8_t *activeCountOut) {
#if !USE_LINE_FOLLOW
    if (activeCountOut) *activeCountOut = 0;
    return false;
#else
    static const uint8_t pins[5] = {PIN_LINE_1, PIN_LINE_2, PIN_LINE_3, PIN_LINE_4, PIN_LINE_5};
    uint8_t activeCount = 0;
    bool eyeActive[5] = {false, false, false, false, false};
    for (uint8_t i = 0; i < 5; i++) {
        uint32_t raw = analogRead(pins[i]);
        bool active = false;
        if (s_lineCal) {
            active = line_level(i, raw) > 0;
        } else {
            active = LINE_DARK_HIGH ? (raw >= LINE_THRESHOLD) : (raw <= LINE_THRESHOLD);
        }
        eyeActive[i] = active;
        if (active) activeCount++;
    }
    if (activeCountOut) *activeCountOut = activeCount;
    // Cham tam nut giao khi >= 3 mat thay vach den HOAC dong thoi ca 2 mat ngoai cung (trai & phai)
    return (activeCount >= 3) || (eyeActive[0] && eyeActive[4]);
#endif
}

// -------------------------------------------------------------
// Doc 5 bit cam bien S1..S5 (bit4=S1 .. bit0=S5; 0 = vach den, 1 = nen trang)
// Vi du: mat giua S3 thay vach den -> 0b11011 (27) -> "11011".
// -------------------------------------------------------------
uint8_t pid_line_read_bits(bool *contrastOkOut) {
#if !USE_LINE_FOLLOW
    if (contrastOkOut) *contrastOkOut = false;
    return LINE_STATE_DEFAULT_WHITE;
#else
    static const uint8_t pins[5] = {PIN_LINE_1, PIN_LINE_2, PIN_LINE_3, PIN_LINE_4, PIN_LINE_5};
    uint8_t bits = 0;
    uint16_t minRaw = 4095, maxRaw = 0;
    for (uint8_t i = 0; i < 5; i++) {
        uint32_t raw = analogRead(pins[i]);
        if (raw < minRaw) minRaw = (uint16_t)raw;
        if (raw > maxRaw) maxRaw = (uint16_t)raw;
        bool onBlack = false;
        if (s_lineCal) {
            onBlack = line_level(i, raw) > 0;
        } else {
            onBlack = LINE_DARK_HIGH ? (raw >= LINE_THRESHOLD) : (raw <= LINE_THRESHOLD);
        }
        if (!onBlack) {
            bits |= (uint8_t)(1U << (4 - i));
        }
    }
    bool contrastOk = s_lineCal || ((maxRaw - minRaw) >= SENSOR_MIN_CONTRAST) || (bits != 0x1FU && bits != 0x00U);
    if (contrastOkOut) *contrastOkOut = contrastOk;
    return (uint8_t)(bits & LINE_STATE_BITS_MASK);
#endif
}

uint8_t pid_line_read_bits_filtered(uint8_t sampleCount, bool *contrastOkOut) {
    if (sampleCount <= 1) return pid_line_read_bits(contrastOkOut);
    uint8_t blackVotes[5] = {0, 0, 0, 0, 0};
    uint8_t contrastVotes = 0;
    for (uint8_t s = 0; s < sampleCount; s++) {
        bool cOk = false;
        uint8_t b = pid_line_read_bits(&cOk);
        if (cOk) contrastVotes++;
        for (uint8_t i = 0; i < 5; i++) {
            if ((b & (1U << (4 - i))) == 0) blackVotes[i]++;
        }
        if (s + 1 < sampleCount) delayMicroseconds(1500);
    }
    const uint8_t threshold = (uint8_t)((sampleCount + 1) / 2);
    uint8_t outBits = 0;
    for (uint8_t i = 0; i < 5; i++) {
        if (blackVotes[i] < threshold) {
            outBits |= (uint8_t)(1U << (4 - i));
        }
    }
    if (contrastOkOut) *contrastOkOut = (contrastVotes >= threshold);
    return (uint8_t)(outBits & LINE_STATE_BITS_MASK);
}

void pid_format_line_bits(uint8_t bits5, char outStr[6]) {
    for (uint8_t i = 0; i < 5; i++) {
        outStr[i] = (bits5 & (1U << (4 - i))) ? '1' : '0';
    }
    outStr[5] = '\0';
}

BoardNodeKind pid_classify_board_node(float x_mm, float y_mm) {
    const float tol = 95.0f;
    // Bãi đỗ hai bên (x ~ -140 mm hoặc x ~ 1040 mm)
    if (x_mm < -55.0f || x_mm > 955.0f) {
        return NODE_KIND_BAY;
    }
    const bool x0   = fabsf(x_mm - 0.0f)   <= tol;
    const bool x450 = fabsf(x_mm - 450.0f) <= tol;
    const bool x900 = fabsf(x_mm - 900.0f) <= tol;
    const bool y0   = fabsf(y_mm - 0.0f)   <= tol;
    const bool y450 = fabsf(y_mm - 450.0f) <= tol;
    const bool y900 = fabsf(y_mm - 900.0f) <= tol;

    if (x450 && y450) return NODE_KIND_CENTER; // B2
    if ((x0 || x900) && (y0 || y900)) return NODE_KIND_CORNER; // A1, C1, A3, C3
    if ((x450 && (y0 || y900)) || (y450 && (x0 || x900))) return NODE_KIND_EDGE; // B1, B3, A2, C2
    return NODE_KIND_UNKNOWN;
}

static bool is_diagonal_heading(float headingRad) {
    // Kiem tra huong cheo +-45 do (0.785 rad) hoac +-135 do (2.356 rad)
    const float a = fabsf(wrap_angle_rad(headingRad));
    return (fabsf(a - 0.785398f) < 0.38f) || (fabsf(a - 2.356194f) < 0.38f);
}

bool pid_verify_node_line_bits(BoardNodeKind nodeKind, float targetHeadingRad, uint8_t bits5) {
    const uint8_t b = (uint8_t)(bits5 & LINE_STATE_BITS_MASK);
    const uint8_t core3 = (uint8_t)((b >> 1) & 0x07U); // S2, S3, S4 (0 = den, 1 = trang)
    // Core3 hop le khi S3=0 (x0x: 101=5, 001=1, 100=4, 000=0) hoac lech nhe 1 mat trong (011=3, 110=6)
    const bool coreHasCenteredBlack = (core3 == 0x05U || core3 == 0x01U || core3 == 0x04U);

    switch (nodeKind) {
        case NODE_KIND_EDGE:
            // B1, B3, A2, C2 (nga ba chu T 90 do): chuan 11011 (0x1B), 10011 (0x13), 11001 (0x19),
            // hoac cham vach ngang nga tu ngay sat tam (00011, 11000, 00000) nhung TUYET DOI khong phai 11111 hay lech han ra ngoai
            if (b == 0x1BU || b == 0x13U || b == 0x19U || b == 0x11U) return true;
            // Khi xe vua dung ngay tam nga ba T (NAV_DRIVE), ca vach ngang cung nam duoi thanh cam bien -> S3=0 kem it nhat 1 mat ke
            if ((b & 0x04U) == 0 && b != 0x1CU && b != 0x07U) return true;
            return false;

        case NODE_KIND_CORNER:
            if (is_diagonal_heading(targetHeadingRad)) {
                // Quay vao duong cheo tam (+-45, +-135): chap nhan 11011, 01010, hoac 3 mat loi la 101 / 001 / 100
                return coreHasCenteredBlack || (core3 == 0x00U && b != 0x1FU);
            } else {
                // Quay theo canh ngang/doc (0, +-90, 180): 11011, 10011, 11001, hoac 01011 (0x0B), 11010 (0x1A)
                // Loai tru 11111 (ngoai bien) va 11100 (0x1C) / 00111 (0x07) (bi lo sang nhanh cheo 45 do)
                if (b == 0x1FU || b == 0x1CU || b == 0x07U || b == 0x1EU || b == 0x0FU) return false;
                return coreHasCenteredBlack || ((b & 0x04U) == 0);
            }

        case NODE_KIND_CENTER:
            // Tam B2 (8 nhanh 45 do): chi xet 3 mat loi S2, S3, S4 co bat vach (101, 001, 100, hoac 000 ngay tam giao)
            return coreHasCenteredBlack || (core3 == 0x00U);

        case NODE_KIND_BAY:
            // Tai bai do: chap nhan neu bat duoc vach cua ngo (khac 11111)
            return b != 0x1FU;

        default:
            // Tren doan duong hoac vi tri bat ky: it nhat 1 trong 3 mat loi S2..S4 bat vach den
            return (core3 != 0x07U);
    }
}

uint8_t pid_build_line_state_byte(BoardNodeKind nodeKind, float targetHeadingRad, bool *verifiedOut) {
    bool contrastOk = false;
    const uint8_t bits5 = pid_line_read_bits_filtered(3, &contrastOk);
    const bool verified = pid_verify_node_line_bits(nodeKind, targetHeadingRad, bits5);
    if (verifiedOut) *verifiedOut = verified;
    uint8_t state = (uint8_t)(bits5 & LINE_STATE_BITS_MASK);
    if (contrastOk) state |= LINE_STATE_CONTRAST_OK;
    if (verified)   state |= LINE_STATE_VERIFIED;
    return state;
}

// -------------------------------------------------------------
// pid_dt: tính dt (giây) từ lần gọi trước, kẹp [1ms, 50ms].
// -------------------------------------------------------------
static float pid_dt(uint32_t &lastUs) {
    uint32_t nowUs = micros();
    float dt = lastUs ? (nowUs - lastUs) * 1e-6f : 0.005f;
    lastUs = nowUs;
    return clampf(dt, 0.001f, 0.05f);
}

// -------------------------------------------------------------

void pid_init(void) {
    line_sensors_init();
    line_cal_load();
    line_learn_button_init();
    line_run_button_init();
}

void pid_update(bool navigationIdle) {
    s_navigationIdle = navigationIdle;
    line_learn_button_poll();
    line_run_button_poll();
    line_learn_serial();
    line_learn_update();
    line_run_update();
}

void pid_cancel_learning(void) { line_learn_cancel(); }
void pid_stop_line_run(void) { line_run_stop(); }

void pid_reset_line_tracking(void) {
    s_lineIntegral = s_linePrevError = 0;
    s_lastLinePidUs = 0;
    s_linePidFirst = true;
}

float pid_turn_output(float error) {
    float dt = pid_dt(s_lastTurnPidUs);
    if ((error > 0.0f && s_turnPrevError < 0.0f) || (error < 0.0f && s_turnPrevError > 0.0f)) {
        s_turnIntegral = 0.0f; // Xoa tich phan ngay khi qua tam goc dich de chong vot lo
    }
    s_turnIntegral = clampf(s_turnIntegral + error * dt, -TURN_PID_I_LIMIT, TURN_PID_I_LIMIT);
    float derivative = s_turnPidFirst ? 0.0f : (error - s_turnPrevError) / dt;
    s_turnPidFirst = false;
    s_turnPrevError = error;
    return TURN_PID_KP * error + TURN_PID_KI * s_turnIntegral + TURN_PID_KD * derivative;
}

float pid_line_output(float error) {
    float dt = pid_dt(s_lastLinePidUs);
    if (fabsf(error) < LINE_PID_DEADZONE) error = 0;
    s_lineIntegral = clampf(s_lineIntegral + error * dt, -LINE_PID_I_LIMIT, LINE_PID_I_LIMIT);
    float derivative = s_linePidFirst ? 0.0f : (error - s_linePrevError) / dt;
    s_linePidFirst = false;
    s_linePrevError = error;
    return LINE_PID_KP * error + LINE_PID_KI * s_lineIntegral + LINE_PID_KD * derivative;
}
