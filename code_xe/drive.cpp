#include "drive.h"
#include "config.h"
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

Pose g_pose = {0, 0, 0};
float g_yaw_offset = 0.0f;
float g_path_mm = 0.0f;

// Goc yaw tich luy tho (rad) trong khung ban co (+Y xuong) truoc khi cong MPU_MOUNT_YAW_OFFSET_RAD va g_yaw_offset
static float s_mpuRawYaw = 0.0f;

// ---------- PWM (khac nhau giua core 2.x va 3.x) ----------
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwm_attach(int pin, int ch) { (void)ch; ledcAttach(pin, PWM_FREQ_HZ, 8); }
static void pwm_write(int pin, int ch, int duty) { (void)ch; ledcWrite(pin, duty); }
#else
static void pwm_attach(int pin, int ch) { ledcSetup(ch, PWM_FREQ_HZ, 8); ledcAttachPin(pin, ch); }
static void pwm_write(int pin, int ch, int duty) { (void)pin; ledcWrite(ch, duty); }
#endif

// ---------- Encoder (x2: ngat tren canh kenh A) ----------
static volatile int32_t s_ticksA = 0, s_ticksB = 0;

static void IRAM_ATTR isr_enc_a() {
    bool a = digitalRead(PIN_ENC_A_A), b = digitalRead(PIN_ENC_A_B);
    s_ticksA += (a != b) ? 1 : -1;
}
static void IRAM_ATTR isr_enc_b() {
    bool a = digitalRead(PIN_ENC_B_A), b = digitalRead(PIN_ENC_B_B);
    s_ticksB += (a != b) ? 1 : -1;
}

// ---------- MPU6050 (doc thanh ghi truc tiep, khong can thu vien) ----------
#define MPU_ADDR 0x68
static bool s_gyroOk = false;
static float s_gyroBias = 0.0f;   // deg/s
static uint8_t s_gyroReadFailures = 0;
bool drive_gyro_ok(void) { return s_gyroOk; }

// Dau gyro luc chay (tu dong dao khi phat hien nguoc chieu so voi encoder) + bo tich luy chan doan quay
static float s_gyroSignRt = 1.0f;
static float s_accGyro = 0.0f, s_accEnc = 0.0f;       // rad, tich luy tu lan drive_probe_reset()
static float s_cmdL = 0.0f, s_cmdR = 0.0f;            // lenh banh gan nhat (de biet xe dang dung yen)
static float s_yawRateRadS = 0.0f;
static float s_gyroHeadingRad = 0.0f;
static float s_stillSec = 0.0f;                       // thoi gian xe dung yen lien tuc (s)

static bool mpu_read_gz(float *dps) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x47);                       // GYRO_ZOUT_H
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)2) != 2) return false;
    int16_t raw = (int16_t)((Wire.read() << 8) | Wire.read());
    *dps = raw / 65.5f;                     // +-500 dps (dau do GYRO_SIGN xu ly mot lan duy nhat o drive_update)
    return true;
}

// Doc gia toc ngang X/Y (da nhan MPU_ACCEL_XY_SIGN = -1.0f do MPU6050 lap nguoc 180 do ve duoi xe)
bool mpu_read_accel_xy(float *ax_g, float *ay_g) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);                       // ACCEL_XOUT_H
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)4) != 4) return false;
    int16_t rawX = (int16_t)((Wire.read() << 8) | Wire.read());
    int16_t rawY = (int16_t)((Wire.read() << 8) | Wire.read());
    if (ax_g) *ax_g = (rawX / 16384.0f) * MPU_ACCEL_XY_SIGN;
    if (ay_g) *ay_g = (rawY / 16384.0f) * MPU_ACCEL_XY_SIGN;
    return true;
}

static void gyro_init(void) {
#if USE_GYRO
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(400000);
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00);          // danh thuc
    if (Wire.endTransmission() != 0) { Serial.println("[IMU] MPU6050 khong phan hoi -> dung encoder"); return; }
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(); // +-500dps
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(); // DLPF 44Hz
    delay(100);
    // Hieu chinh offset luc dung yen
    float mean = 0.0f, spread = 99.0f;
    int n = 0;
    for (int attempt = 0; attempt < 3 && spread > 1.5f; attempt++) {   // giu xe dung yen; lap lai neu bi rung
        float sum = 0, sum2 = 0, v; n = 0;
        for (int i = 0; i < 300; i++) { if (mpu_read_gz(&v)) { sum += v; sum2 += v * v; n++; } delay(3); }
        if (n < 100) continue;
        mean = sum / n;
        spread = sqrtf(fmaxf(0.0f, sum2 / n - mean * mean));
        if (spread > 1.5f) Serial.printf("[IMU] hieu chinh bi rung (std=%.2f dps), thu lai\n", spread);
    }
    if (n < 100) { Serial.println("[IMU] doc loi -> dung encoder"); return; }
    s_gyroBias = mean;
    s_gyroOk = true;
    Serial.printf("[IMU] OK, bias=%.3f dps (mount_offset=%.2f rad)\n", s_gyroBias, (double)MPU_MOUNT_YAW_OFFSET_RAD);
#endif
}

float wrap_angle_rad(float angle) {
    while (angle > (float)M_PI)  angle -= 2.0f * (float)M_PI;
    while (angle <= -(float)M_PI) angle += 2.0f * (float)M_PI;
    return angle;
}

float drive_wrap_pi(float a) {
    return wrap_angle_rad(a);
}

float get_robot_heading_rad(void) {
    return wrap_angle_rad(s_mpuRawYaw + (float)MPU_MOUNT_YAW_OFFSET_RAD + g_yaw_offset);
}

// ---------- API ----------
void drive_init(void) {
    pinMode(PIN_DRV_EEP, OUTPUT);
    digitalWrite(PIN_DRV_EEP, HIGH);        // bat driver
    pwm_attach(PIN_A_IN1, 0); pwm_attach(PIN_A_IN2, 1);
    pwm_attach(PIN_B_IN1, 2); pwm_attach(PIN_B_IN2, 3);
    drive_stop();

    pinMode(PIN_ENC_A_A, INPUT_PULLUP); pinMode(PIN_ENC_A_B, INPUT_PULLUP);
    pinMode(PIN_ENC_B_A, INPUT_PULLUP); pinMode(PIN_ENC_B_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_A_A), isr_enc_a, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_B_A), isr_enc_b, CHANGE);

    gyro_init();
    s_gyroHeadingRad = 0.0f;
    s_mpuRawYaw = 0.0f;
    g_yaw_offset = wrap_angle_rad((float)INITIAL_HEADING_RAD - (float)MPU_MOUNT_YAW_OFFSET_RAD);
    g_pose.theta = get_robot_heading_rad();
}

static void motor_write(int pin1, int ch1, int pin2, int ch2, float cmd, bool invert) {
    if (invert) cmd = -cmd;
    int duty = (int)fminf(fabsf(cmd), (float)PWM_MAX);
    if (cmd > 0)      { pwm_write(pin1, ch1, duty); pwm_write(pin2, ch2, 0); }
    else if (cmd < 0) { pwm_write(pin1, ch1, 0);    pwm_write(pin2, ch2, duty); }
    else              { pwm_write(pin1, ch1, 0);    pwm_write(pin2, ch2, 0); }
}

static uint32_t s_fwdRampStartMs = 0;
static bool     s_fwdRampActive  = false;

void drive_set(float left, float right, bool segmentRampApplied) {
    // Soft-start ramp (400 ms) khi bat dau chay tien 2 banh de chong boc dau lam nhac thanh TCRT5000L khoi mat bat.
    // Giu nguyen phan chenh lech lai (steer = (left - right)/2) va phanh dung tuc thoi khi left <= 0 hoac right <= 0.
    if (!segmentRampApplied && left > 0.5f && right > 0.5f) {
        const uint32_t nowMs = millis();
        if (!s_fwdRampActive) {
            s_fwdRampActive = true;
            s_fwdRampStartMs = nowMs;
        }
        const uint32_t elapsed = nowMs - s_fwdRampStartMs;
        if (elapsed < (uint32_t)DRIVE_SOFT_START_RAMP_MS) {
            const float avg = 0.5f * (left + right);
            const float diff = 0.5f * (left - right);
            const float minFloor = fminf(avg, (float)MIN_DRIVE_PWM);
            const float ratio = (float)elapsed / (float)DRIVE_SOFT_START_RAMP_MS;
            const float rampedAvg = minFloor + (avg - minFloor) * ratio;
            left  = fmaxf(0.0f, rampedAvg + diff);
            right = fmaxf(0.0f, rampedAvg - diff);
        }
    } else {
        s_fwdRampActive = false;
    }

    if (segmentRampApplied) {
        left = constrain(left, 0.f, (float)MAX_DRIVE_PWM);
        right = constrain(right, 0.f, (float)MAX_DRIVE_PWM);
    }
    s_cmdL = left; s_cmdR = right;
    float a = MOTOR_A_IS_LEFT ? left : right;
    float b = MOTOR_A_IS_LEFT ? right : left;
    motor_write(PIN_A_IN1, 0, PIN_A_IN2, 1, a, MOTOR_A_INVERT);
    motor_write(PIN_B_IN1, 2, PIN_B_IN2, 3, b, MOTOR_B_INVERT);
}

void drive_stop(void) { drive_set(0, 0); }

void drive_set_position(float x_mm, float y_mm) { g_pose.x_mm = x_mm; g_pose.y_mm = y_mm; }

void drive_set_heading(float theta) {
    g_yaw_offset = wrap_angle_rad(theta - (s_mpuRawYaw + (float)MPU_MOUNT_YAW_OFFSET_RAD));
    g_pose.theta = get_robot_heading_rad();
}

void drive_sync_heading_from_aruco(int16_t heading_mrad) {
    float qr_heading_rad = (float)heading_mrad / 1000.0f;
    g_yaw_offset = wrap_angle_rad(qr_heading_rad - (s_mpuRawYaw + (float)MPU_MOUNT_YAW_OFFSET_RAD));
    g_pose.theta = get_robot_heading_rad();
}

void drive_update(void) {
    static int32_t lastA = 0, lastB = 0;
    static uint32_t lastUs = 0;
    uint32_t now = micros();
    float dt = lastUs ? (now - lastUs) * 1e-6f : 0.0f;
    lastUs = now;

    int32_t ta, tb;
    drive_encoder_get_ticks(&ta, &tb);
    const bool ticksMoved = (ta != lastA) || (tb != lastB);
    const float mm_per_tick = (2.0f * (float)M_PI * WHEEL_RADIUS_MM) / ENC_TICKS_PER_REV;
    float dA = (ta - lastA) * mm_per_tick;
    float dB = (tb - lastB) * mm_per_tick;
    lastA = ta; lastB = tb;
    float dL = MOTOR_A_IS_LEFT ? dA : dB;
    float dR = MOTOR_A_IS_LEFT ? dB : dA;

    float ds = 0.5f * (dL + dR);
    g_path_mm += fabsf(ds);
    float dth_enc = (dL - dR) / WHEEL_BASE_MM;      // khung y xuong: trai nhanh hon -> xoay cung chieu kim dong ho (+)
    s_accEnc += dth_enc;
    float dth = dth_enc;
    s_yawRateRadS = dt > 0.0f ? dth_enc / dt : 0.0f;

    // Xe dung yen: lenh banh = 0 va encoder khong nhay xung
    const bool stationary = (fabsf(s_cmdL) < 0.5f && fabsf(s_cmdR) < 0.5f && !ticksMoved);
    if (dt > 0.0f && dt < 0.1f) s_stillSec = stationary ? (s_stillSec + dt) : 0.0f;
#if USE_GYRO
    if (s_gyroOk && dt > 0.0f && dt < 0.1f) {
        float gz;
        if (mpu_read_gz(&gz)) {
            s_gyroReadFailures = 0;
            // Tu theo doi bias khi xe dung yen:
            // - 0.4s..1.0s: tinh chinh muot sai lech nho (< 6 dps)
            // - > 1.0s: mo rong nguong (< 80 dps) de tu phuc hoi neu luc bat nguon bi rung tay
            if (stationary) {
                if (s_stillSec > 1.0f && fabsf(gz - s_gyroBias) < 80.0f) {
                    s_gyroBias += 0.05f * (gz - s_gyroBias);
                } else if (s_stillSec > 0.4f && fabsf(gz - s_gyroBias) < 6.0f) {
                    s_gyroBias += 0.02f * (gz - s_gyroBias);
                }
                // Khoa tich phan goc khi xe dung yen -> yaw_rad dung yen tuyet doi 0.000 rad/s
                dth = 0.0f;
            } else {
                float rate = gz - s_gyroBias;
                if (fabsf(rate) < 0.12f) rate = 0.0f; // vung chet chong troi nho
                // gz>0 = nguoc chieu kim dong ho (truc Z len); khung y xuong -> GYRO_SIGN (-1) va dau chay-thuc s_gyroSignRt
                float dth_gyro = GYRO_SIGN * s_gyroSignRt * rate * (float)M_PI / 180.0f * dt;
                s_accGyro += dth_gyro;
                s_gyroHeadingRad = wrap_angle_rad(s_gyroHeadingRad + dth_gyro);
                s_yawRateRadS = dth_gyro / dt;
                dth = GYRO_WEIGHT * dth_gyro + (1.0f - GYRO_WEIGHT) * dth_enc;
            }

        } else if (++s_gyroReadFailures >= GYRO_READ_FAILURE_LIMIT) {
            s_gyroOk = false;
            Serial.println("[IMU] mat ket noi MPU6050, tiep tuc bang encoder");
        }
    }
#endif
    float prevHeading = get_robot_heading_rad();
    s_mpuRawYaw = wrap_angle_rad(s_mpuRawYaw + dth);
    float newHeading = get_robot_heading_rad();
    float mid = wrap_angle_rad(prevHeading + 0.5f * dth);
    g_pose.x_mm += ds * cosf(mid);
    g_pose.y_mm += ds * sinf(mid);
    g_pose.theta = newHeading;
}

void drive_encoder_get_ticks(int32_t *ticksA, int32_t *ticksB) {
    noInterrupts();
    if (ticksA) *ticksA = ENC_A_INVERT ? -s_ticksA : s_ticksA;
    if (ticksB) *ticksB = ENC_B_INVERT ? -s_ticksB : s_ticksB;
    interrupts();
}

// ---------- Chan doan chieu quay (gyro so voi encoder) ----------
void drive_probe_reset(void) { s_accGyro = 0.0f; s_accEnc = 0.0f; }
void drive_probe_get(float *gyro_rad, float *enc_rad) {
    if (gyro_rad) *gyro_rad = s_accGyro;
    if (enc_rad) *enc_rad = s_accEnc;
}
// Gyro bi nguoc dau: dao dau chay-thuc va sua lai goc da tich luy sai (phan gyro chiem GYRO_WEIGHT)
void drive_flip_gyro_sign(void) {
    s_mpuRawYaw = wrap_angle_rad(s_mpuRawYaw - 2.0f * GYRO_WEIGHT * s_accGyro);
    s_accGyro = -s_accGyro;
    s_gyroSignRt = -s_gyroSignRt;
    g_pose.theta = get_robot_heading_rad();
}
float drive_gyro_sign_runtime(void) { return s_gyroSignRt; }
void drive_disable_gyro(void) { s_gyroOk = false; }
float drive_yaw_rate_rad_s(void) { return s_yawRateRadS; }

float drive_gyro_heading_rad(void) { return s_gyroHeadingRad; }
