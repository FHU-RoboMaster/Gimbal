#pragma once

#include <cmath>
#include <cstdint>

#include "pid.hpp"

// Owned by the 1 kHz control thread. A fault during active control must not
// restart the previous command when the sensor begins publishing again.
class GimbalGuard
{
 public:
  enum class Fault : uint8_t
  {
    NONE,
    IMU_TIMEOUT,
    INVALID_FEEDBACK,
    FROZEN_GYRO,
    INVALID_OUTPUT
  };

  static constexpr uint32_t TIMEOUT_US = 50000;

  bool Allow(bool active, uint64_t gyro_age_us, uint64_t euler_age_us,
             uint64_t period_us, bool feedback_ok, float gyro_z, float motor_omega)
  {
    if (!active)
    {
      fault_ = Fault::NONE;
      unchanged_us_ = 0;
      return false;
    }
    if (fault_ != Fault::NONE) return false;

    if (gyro_age_us > TIMEOUT_US || euler_age_us > TIMEOUT_US)
    {
      fault_ = Fault::IMU_TIMEOUT;
    }
    else if (!feedback_ok || period_us == 0 || period_us > TIMEOUT_US ||
             !std::isfinite(gyro_z) || !std::isfinite(motor_omega))
    {
      fault_ = Fault::INVALID_FEEDBACK;
    }
    else
    {
      // The encoder measures relative motion, the IMU measures body motion.
      // Only diagnose an exactly frozen sample, not a difference in speeds.
      if (std::abs(motor_omega) >= 0.5f && gyro_z == last_gyro_z_)
      {
        unchanged_us_ += static_cast<uint32_t>(period_us);
        if (unchanged_us_ >= TIMEOUT_US) fault_ = Fault::FROZEN_GYRO;
      }
      else
      {
        unchanged_us_ = 0;
      }
      last_gyro_z_ = gyro_z;
    }
    return fault_ == Fault::NONE;
  }

  bool CheckOutput(float pit, float yaw)
  {
    if (!std::isfinite(pit) || !std::isfinite(yaw)) fault_ = Fault::INVALID_OUTPUT;
    return fault_ == Fault::NONE;
  }

  Fault GetFault() const { return fault_; }

 private:
  Fault fault_ = Fault::NONE;
  uint32_t unchanged_us_ = 0;
  float last_gyro_z_ = 0.0f;
};

// Clear the integral alone so feedback history and braking remain available.
inline float CalculateYawRate(LibXR::PID<float>& pid, float target, float previous,
                              float feedback, float dt)
{
  constexpr float kStopBand = 0.01f;  // rad/s, only gates the integrator
  const bool stopping = std::abs(target) <= kStopBand;
  if (stopping || target * previous < 0.0f) pid.SetIntegralError(0.0f);
  const float output = pid.Calculate(target, feedback, dt);
  // Discard braking error each cycle, including the last sample before restart.
  if (stopping) pid.SetIntegralError(0.0f);
  return output;
}
