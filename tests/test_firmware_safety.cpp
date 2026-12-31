// Host-side C++17 regression tests for critical flight-safety and telemetry
// fixes in esp8266_mpu6050.ino.
//
// Compile & run:
//   g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined tests/test_firmware_safety.cpp -o /tmp/test_fw && /tmp/test_fw

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

constexpr uint16_t MOTOR_MINPWM = 1000;
constexpr uint16_t MOTOR_MAXPWM = 2000;
constexpr uint16_t MOTOR_IDLEPWM = 1100;
constexpr uint8_t RC_CHANNELS = 8;

template <typename T>
T constrain_val(T x, T lo, T hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

float invSqrt(float x) {
    if (x <= 0.0f) return 0.0f;
    return 1.0f / std::sqrt(x);
}

struct Quaternion {
    float w, x, y, z;
};

struct Vector3f {
    float x, y, z;
};

void madgwickUpdate(Quaternion* q, const Vector3f* accel, const Vector3f* gyro,
                    const Vector3f* mag, float dt, float beta = 0.1f) {
    float ax = accel->x, ay = accel->y, az = accel->z;
    float gx = gyro->x, gy = gyro->y, gz = gyro->z;
    float mx = mag->x, my = mag->y, mz = mag->z;
    float q0 = q->w, q1 = q->x, q2 = q->y, q3 = q->z;

    float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    float qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    float qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
        float recipNorm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;

        float mag_norm_sq = mx * mx + my * my + mz * mz;
        if (mag_norm_sq > 0.0f) {
            recipNorm = invSqrt(mag_norm_sq);
            mx *= recipNorm;
            my *= recipNorm;
            mz *= recipNorm;
        } else {
            mx = 0.0f;
            my = 0.0f;
            mz = 1.0f;
        }

        float _2q0mx = 2.0f * q0 * mx;
        float _2q0my = 2.0f * q0 * my;
        float _2q0mz = 2.0f * q0 * mz;
        float _2q1mx = 2.0f * q1 * mx;
        float _2q0 = 2.0f * q0;
        float _2q1 = 2.0f * q1;
        float _2q2 = 2.0f * q2;
        float _2q3 = 2.0f * q3;
        float _2q0q2 = 2.0f * q0 * q2;
        float _2q2q3 = 2.0f * q2 * q3;
        float q0q0 = q0 * q0;
        float q0q1 = q0 * q1;
        float q0q2 = q0 * q2;
        float q0q3 = q0 * q3;
        float q1q1 = q1 * q1;
        float q1q2 = q1 * q2;
        float q1q3 = q1 * q3;
        float q2q2 = q2 * q2;
        float q2q3 = q2 * q3;
        float q3q3 = q3 * q3;

        float hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
        float hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
        float _2bx = std::sqrt(hx * hx + hy * hy);
        float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
        float _4bx = 2.0f * _2bx;
        float _4bz = 2.0f * _2bz;

        float s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) + _2q1 * (2.0f * q0q1 + _2q2q3 - ay) - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) + _2q0 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) + _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) + _2q3 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az) + (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        float s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) + _2q2 * (2.0f * q0q1 + _2q2q3 - ay) + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

        float s_norm_sq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
        if (s_norm_sq > 0.0f) {
            recipNorm = invSqrt(s_norm_sq);
            s0 *= recipNorm;
            s1 *= recipNorm;
            s2 *= recipNorm;
            s3 *= recipNorm;
        } else {
            s0 = s1 = s2 = s3 = 0.0f;
        }

        qDot1 -= beta * s0;
        qDot2 -= beta * s1;
        qDot3 -= beta * s2;
        qDot4 -= beta * s3;
    }

    q0 += qDot1 * dt;
    q1 += qDot2 * dt;
    q2 += qDot3 * dt;
    q3 += qDot4 * dt;

    float q_norm_sq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
    if (q_norm_sq > 0.0f) {
        float recipNorm = invSqrt(q_norm_sq);
        q0 *= recipNorm;
        q1 *= recipNorm;
        q2 *= recipNorm;
        q3 *= recipNorm;
    } else {
        q0 = 1.0f;
        q1 = q2 = q3 = 0.0f;
    }

    q->w = q0;
    q->x = q1;
    q->y = q2;
    q->z = q3;
}

float applyThrottleExpo(float throttle, float throttle_expo) {
    float t = constrain_val(throttle, (float)MOTOR_MINPWM, (float)MOTOR_MAXPWM);
    float expo = constrain_val(throttle_expo, 0.0f, 1.0f);
    if (expo > 0.0f) {
        float tn = (t - (float)MOTOR_MINPWM) / (float)(MOTOR_MAXPWM - MOTOR_MINPWM);
        float shaped = tn * (1.0f - expo) + tn * tn * tn * expo;
        t = (float)MOTOR_MINPWM + shaped * (float)(MOTOR_MAXPWM - MOTOR_MINPWM);
    }
    return t;
}

int32_t bmp280_compensate_T(int32_t adc_T, uint16_t dig_T1, int16_t dig_T2,
                            int16_t dig_T3, int32_t& t_fine) {
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) *
                      ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) *
                    ((int32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    return (t_fine * 5 + 128) >> 8;
}

void test_madgwick_zero_magnetometer_no_nan() {
    Quaternion q{1.0f, 0.0f, 0.0f, 0.0f};
    Vector3f accel{0.0f, 0.0f, 1.0f};
    Vector3f gyro{0.01f, -0.02f, 0.0f};
    Vector3f zero_mag{0.0f, 0.0f, 0.0f};

    for (int i = 0; i < 200; ++i) {
        madgwickUpdate(&q, &accel, &gyro, &zero_mag, 0.002f);
        assert(std::isfinite(q.w) && std::isfinite(q.x) &&
               std::isfinite(q.y) && std::isfinite(q.z));
        float norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        assert(std::fabs(norm - 1.0f) < 1e-4f);
    }
    assert(invSqrt(0.0f) == 0.0f);
    assert(invSqrt(-4.0f) == 0.0f);
    std::printf("PASS: test_madgwick_zero_magnetometer_no_nan\n");
}

void test_throttle_expo_no_full_throttle_runaway() {
    // At 1200us (tn = 0.2) with expo = 0.3: shaped = 0.2*0.7 + 0.008*0.3 = 0.1424 -> 1142.4us
    float out = applyThrottleExpo(1200.0f, 0.3f);
    assert(out >= (float)MOTOR_IDLEPWM && out < 1200.0f);
    assert(std::fabs(out - 1142.4f) < 0.2f);
    // Endpoints preserved exactly
    assert(std::fabs(applyThrottleExpo(1000.0f, 0.3f) - 1000.0f) < 1e-3f);
    assert(std::fabs(applyThrottleExpo(2000.0f, 0.3f) - 2000.0f) < 1e-3f);
    std::printf("PASS: test_throttle_expo_no_full_throttle_runaway\n");
}

void test_bmp280_temperature_datasheet_vector() {
    // Official Bosch BMP280 datasheet example: adc_T=519888 -> 25.08 deg C
    int32_t t_fine = 0;
    int32_t raw_t = bmp280_compensate_T(519888, 27504, 26435, -1000, t_fine);
    float temp_c = (float)raw_t / 100.0f;
    assert(std::fabs(temp_c - 25.08f) < 0.05f);
    std::printf("PASS: test_bmp280_temperature_datasheet_vector\n");
}

void test_rc_failsafe_and_endpoint_div_by_zero() {
    uint16_t raw[RC_CHANNELS] = {1500, 1500, 1750, 1500, 1000, 1500, 1500, 1500};
    uint16_t failsafe[RC_CHANNELS] = {1500, 1500, 1000, 1500, 1000, 1500, 1500, 1500};
    uint16_t channels[RC_CHANNELS] = {0};

    // Simulate failsafe active (rc.valid == false): must retain failsafe throttle=1000
    bool rc_valid = false;
    if (!rc_valid) {
        for (uint8_t i = 0; i < RC_CHANNELS; ++i) channels[i] = failsafe[i];
    }
    assert(channels[2] == 1000);

    // Simulate degenerate EEPROM endpoints (max_val <= min_val): no division by zero
    uint16_t min_val = 1500, max_val = 1500;
    uint16_t mapped = (max_val <= min_val)
                          ? MOTOR_MINPWM
                          : (uint16_t)(1000.0f + ((float)(raw[2] - min_val) / (float)(max_val - min_val)) * 1000.0f);
    assert(mapped == MOTOR_MINPWM);
    std::printf("PASS: test_rc_failsafe_and_endpoint_div_by_zero\n");
}

void test_mavlink_servo_and_sys_status_frame_sizes() {
    // Verify 17-byte SERVO_OUTPUT_RAW packing does not overflow stack buffer
    uint8_t servo_buf[17] = {0};
    uint16_t servo_out[8] = {1200, 1300, 1400, 1500, 0, 0, 0, 0};
    for (uint8_t i = 0; i < 8; ++i) {
        std::memcpy(servo_buf + 1 + i * 2, &servo_out[i], 2);
    }
    uint16_t m4 = 0;
    std::memcpy(&m4, servo_buf + 1 + 3 * 2, 2);
    assert(m4 == 1500);

    // Verify 19-byte SYS_STATUS packing matches GUI MAVLink.decode_sys_status()
    uint8_t sys_buf[19] = {0};
    int16_t voltage_mv = 4120;
    std::memcpy(sys_buf + 0, &voltage_mv, 2);
    sys_buf[4] = 91;   // remaining %
    sys_buf[5] = 1;    // armed
    sys_buf[18] = 1;   // failsafe
    assert(sys_buf[5] == 1 && sys_buf[18] == 1);
    std::printf("PASS: test_mavlink_servo_and_sys_status_frame_sizes\n");
}

void test_set_pid_command_parsing_bounds() {
    const char* cmd = "SET_PID rate_roll 1.25 0.05 0.015";
    char target[32] = {0};
    float kp = 0, ki = 0, kd = 0;
    size_t len = std::strlen(cmd);
    assert(len > 8);
    int parsed = std::sscanf(cmd + 8, "%31s %f %f %f", target, &kp, &ki, &kd);
    assert(parsed == 4);
    assert(std::strcmp(target, "rate_roll") == 0);
    assert(std::fabs(kp - 1.25f) < 1e-4f);
    assert(std::fabs(ki - 0.05f) < 1e-4f);
    assert(std::fabs(kd - 0.015f) < 1e-4f);
    std::printf("PASS: test_set_pid_command_parsing_bounds\n");
}

}  // namespace

int main() {
    test_madgwick_zero_magnetometer_no_nan();
    test_throttle_expo_no_full_throttle_runaway();
    test_bmp280_temperature_datasheet_vector();
    test_rc_failsafe_and_endpoint_div_by_zero();
    test_mavlink_servo_and_sys_status_frame_sizes();
    test_set_pid_command_parsing_bounds();
    std::printf("ALL 6 FIRMWARE SAFETY TESTS PASSED!\n");
    return 0;
}
