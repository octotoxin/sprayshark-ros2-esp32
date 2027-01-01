#include "motors.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include <Basicmicro.h>
#include <HardwareSerial.h>

#include "esp_log.h"
#include "esp_timer.h"

namespace {

constexpr char kLogTag[] = "motors";
constexpr uint32_t kRoboClawBaudRate = 38400;
constexpr int8_t kRoboClawRxPin = 16;
constexpr int8_t kRoboClawTxPin = 17;
constexpr uint32_t kRoboClawTimeoutUs = 10000;
constexpr uint8_t kRoboClawAddress = 0x80;
constexpr uint8_t kQuadratureEncoderMode = 0;
constexpr float kWheelRadiusMeters = 0.096F;
constexpr float kEncoderCountsPerWheelRevolution = 4312.0F;
constexpr float kPi = 3.14159265358979323846F;
constexpr float kEncoderCountsPerMeter =
    kEncoderCountsPerWheelRevolution /
    (2.0F * kPi * kWheelRadiusMeters);
constexpr float kMetersPerEncoderCount = 1.0F / kEncoderCountsPerMeter;
// Set these to match each motor's encoder polarity for forward vehicle motion.
constexpr int8_t kM1ForwardSign = 1;
constexpr int8_t kM2ForwardSign = -1;
constexpr uint64_t kMotorControlPeriodUs = 20000;
constexpr float kSpeedEpsilonMps = 0.0001F;
constexpr float kRoboClawCommandTimeoutSeconds = 0.5F;

HardwareSerial roboclaw_uart(2);
Basicmicro roboclaw(&roboclaw_uart, kRoboClawTimeoutUs);
uint32_t m1_max_qpps = 0;
uint32_t m2_max_qpps = 0;
float requested_speed_mps = 0.0F;
float requested_acceleration_mps2 = 0.0F;
float requested_jerk_mps3 = 0.0F;
float commanded_acceleration_mps2 = 0.0F;
uint32_t previous_m1_encoder_count = 0;
uint32_t previous_m2_encoder_count = 0;
int64_t last_update_us = 0;

int64_t signed_encoder_delta(uint32_t current, uint32_t previous)
{
    const uint32_t wrapped_delta = current - previous;
    if (wrapped_delta <= INT32_MAX) {
        return static_cast<int64_t>(wrapped_delta);
    }
    return static_cast<int64_t>(wrapped_delta) - (1LL << 32);
}

float clamp_magnitude(float value, float maximum_magnitude)
{
    if (value > maximum_magnitude) {
        return maximum_magnitude;
    }
    if (value < -maximum_magnitude) {
        return -maximum_magnitude;
    }
    return value;
}

void stop_and_abort(const char *message)
{
    ESP_LOGE(kLogTag, "%s", message);
    roboclaw.SpeedM1M2(kRoboClawAddress, 0, 0);
    abort();
}

}  // namespace

void motors_init()
{
    roboclaw_uart.begin(kRoboClawBaudRate, SERIAL_8N1, kRoboClawRxPin,
                        kRoboClawTxPin);

    if (!roboclaw.SetM1EncoderMode(kRoboClawAddress,
                                   kQuadratureEncoderMode) ||
        !roboclaw.SetM2EncoderMode(kRoboClawAddress,
                                   kQuadratureEncoderMode) ||
        !roboclaw.SetTimeout(kRoboClawAddress,
                             kRoboClawCommandTimeoutSeconds)) {
        stop_and_abort("Unable to configure RoboClaw encoder mode or timeout");
    }

    float m1_kp = 0.0F;
    float m1_ki = 0.0F;
    float m1_kd = 0.0F;
    float m2_kp = 0.0F;
    float m2_ki = 0.0F;
    float m2_kd = 0.0F;
    if (!roboclaw.ReadM1VelocityPID(kRoboClawAddress, m1_kp, m1_ki, m1_kd,
                                    m1_max_qpps) ||
        !roboclaw.ReadM2VelocityPID(kRoboClawAddress, m2_kp, m2_ki, m2_kd,
                                    m2_max_qpps) ||
        m1_max_qpps == 0 || m2_max_qpps == 0) {
        stop_and_abort("Unable to read valid RoboClaw velocity PID settings");
    }

    if (!roboclaw.SpeedM1M2(kRoboClawAddress, 0, 0)) {
        abort();
    }
    if (!roboclaw.ReadEncoders(kRoboClawAddress, previous_m1_encoder_count,
                               previous_m2_encoder_count)) {
        stop_and_abort("Unable to read initial RoboClaw encoder counts");
    }
    last_update_us = esp_timer_get_time();
}

bool motors_set_drive_command(float speed_mps, float acceleration_mps2,
                              float jerk_mps3)
{
    if (!isfinite(speed_mps) || !isfinite(acceleration_mps2) ||
        !isfinite(jerk_mps3) || acceleration_mps2 < 0.0F ||
        jerk_mps3 < 0.0F) {
        return false;
    }

    requested_speed_mps = speed_mps;
    requested_acceleration_mps2 = acceleration_mps2;
    requested_jerk_mps3 = jerk_mps3;
    return true;
}

void motors_update()
{
    const int64_t now_us = esp_timer_get_time();
    const int64_t elapsed_us = now_us - last_update_us;
    if (elapsed_us < static_cast<int64_t>(kMotorControlPeriodUs)) {
        return;
    }
    last_update_us = now_us;
    const float dt = static_cast<float>(elapsed_us) / 1000000.0F;

    uint32_t m1_encoder_count = 0;
    uint32_t m2_encoder_count = 0;
    if (!roboclaw.ReadEncoders(kRoboClawAddress, m1_encoder_count,
                               m2_encoder_count)) {
        stop_and_abort("Unable to read RoboClaw encoder counts");
    }

    const int64_t m1_delta =
        signed_encoder_delta(m1_encoder_count, previous_m1_encoder_count);
    const int64_t m2_delta =
        signed_encoder_delta(m2_encoder_count, previous_m2_encoder_count);
    const float m1_speed_mps =
        static_cast<float>(m1_delta) * kMetersPerEncoderCount / dt *
        static_cast<float>(kM1ForwardSign);
    const float m2_speed_mps =
        static_cast<float>(m2_delta) * kMetersPerEncoderCount / dt *
        static_cast<float>(kM2ForwardSign);
    const float measured_speed_mps = (m1_speed_mps + m2_speed_mps) * 0.5F;
    previous_m1_encoder_count = m1_encoder_count;
    previous_m2_encoder_count = m2_encoder_count;

    const float maximum_speed_qpps =
        static_cast<float>(m1_max_qpps < m2_max_qpps ? m1_max_qpps
                                                     : m2_max_qpps);
    const float signed_speed_limit_qpps =
        maximum_speed_qpps < static_cast<float>(INT32_MAX)
            ? maximum_speed_qpps
            : static_cast<float>(INT32_MAX);
    const float target_speed_limit_mps =
        signed_speed_limit_qpps / kEncoderCountsPerMeter;
    const float target_speed_mps =
        clamp_magnitude(requested_speed_mps, target_speed_limit_mps);
    const float speed_error_mps =
        target_speed_mps - measured_speed_mps;
    const float error_direction = speed_error_mps < 0.0F ? -1.0F : 1.0F;
    float desired_acceleration_mps2 =
        error_direction * fabsf(speed_error_mps) / dt;
    if (requested_acceleration_mps2 > 0.0F) {
        desired_acceleration_mps2 =
            clamp_magnitude(desired_acceleration_mps2,
                            requested_acceleration_mps2);
    }
    if (fabsf(speed_error_mps) <= kSpeedEpsilonMps) {
        desired_acceleration_mps2 = 0.0F;
    }
    const float acceleration_toward_target =
        commanded_acceleration_mps2 * error_direction;
    if (requested_jerk_mps3 > 0.0F && acceleration_toward_target > 0.0F) {
        const float stopping_distance_m =
            acceleration_toward_target * acceleration_toward_target /
                (2.0F * requested_jerk_mps3) -
            0.5F * acceleration_toward_target * dt;
        if (fabsf(speed_error_mps) <= stopping_distance_m) {
            desired_acceleration_mps2 = 0.0F;
        }
    }

    if (requested_jerk_mps3 > 0.0F) {
        const float acceleration_delta_mps2 = clamp_magnitude(
            desired_acceleration_mps2 - commanded_acceleration_mps2,
            requested_jerk_mps3 * dt);
        commanded_acceleration_mps2 += acceleration_delta_mps2;
    } else {
        commanded_acceleration_mps2 = desired_acceleration_mps2;
    }

    const float motor_target_speed_mps =
        measured_speed_mps + commanded_acceleration_mps2 * dt;

    float target_speed_qpps =
        motor_target_speed_mps * kEncoderCountsPerMeter;
    target_speed_qpps =
        clamp_magnitude(target_speed_qpps, signed_speed_limit_qpps);
    const int32_t signed_target_qpps =
        static_cast<int32_t>(lroundf(target_speed_qpps));
    const int32_t m1_target_qpps = signed_target_qpps * kM1ForwardSign;
    const int32_t m2_target_qpps = signed_target_qpps * kM2ForwardSign;
    if (!roboclaw.SpeedM1M2(
            kRoboClawAddress, static_cast<uint32_t>(m1_target_qpps),
            static_cast<uint32_t>(m2_target_qpps))) {
        stop_and_abort("Unable to send RoboClaw speed command");
    }
}
