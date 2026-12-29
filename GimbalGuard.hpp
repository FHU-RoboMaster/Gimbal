#pragma once

#include <cmath>
#include <cstdint>

/**
 * @brief 云台反馈与输出保护，由 1 kHz 控制线程独占。
 *        Gimbal feedback and output checks owned by the 1 kHz control thread.
 *
 * @note 运行中发生故障后，恢复反馈不会自动重启云台。须先进入 RELAX 清除故障。
 *       Restored feedback cannot restart the gimbal after a fault. Enter RELAX
 *       to clear the latch before resuming control.
 */
class GimbalGuard
{
 public:
  /**
   * @brief 禁止闭环输出的故障原因。
   *        Faults that inhibit closed-loop output.
   */
  enum class Fault : uint8_t
  {
    NONE,              ///< 无锁存故障
                       ///< No latched fault
    IMU_TIMEOUT,       ///< IMU 启动后，角速度或欧拉角数据超时
                       ///< Stale gyro or Euler angles after IMU startup
    INVALID_FEEDBACK,  ///< 控制周期异常或反馈无效
                       ///< Invalid control period or feedback
    FROZEN_GYRO,       ///< 偏航电机转动时，陀螺仪 Z 轴读数持续不变
                       ///< Gyro Z reading stuck while the yaw motor is turning
    INVALID_OUTPUT     ///< 俯仰或偏航输出为非有限值
                       ///< Non-finite pitch or yaw output
  };

  /// IMU 数据年龄和控制周期的上限，也是陀螺仪冻结判定时长 (µs)。
  /// Maximum IMU sample age and control period, also the gyro freeze duration (µs).
  static constexpr uint32_t TIMEOUT_US = 50000;

  /**
   * @brief 检查本周期的反馈，决定是否允许闭环解算。
   *        Check feedback before running the control loops for this tick.
   *
   * @param active 当前是否请求闭环控制，false 表示 RELAX。
   *               True for closed-loop control, false for RELAX.
   * @param gyro_age_us 角速度数据年龄 (µs)。
   *                    Age of the gyro sample (µs).
   * @param euler_age_us 欧拉角数据年龄 (µs)。
   *                     Age of the Euler angles (µs).
   * @param period_us 实测控制周期 (µs)，有效范围为 (0, TIMEOUT_US]。
   *                  Measured control period in (0, TIMEOUT_US] (µs).
   * @param feedback_ok 电机反馈更新成功且角度、温度有效。
   *                    Motor updates succeeded and angles and temperatures are valid.
   * @param gyro_z 陀螺仪 Z 轴角速度 (rad/s)。
   *               Gyro Z angular velocity (rad/s).
   * @param motor_omega 偏航电机相对角速度 (rad/s)。
   *                    Relative yaw motor speed (rad/s).
   * @param imu_finite 其余参与控制的 IMU 数据是否均为有限值。
   *                   Whether the other IMU inputs used for control are finite.
   *
   * @return 已请求闭环控制且反馈检查通过时返回 true。
   *         True when closed-loop control is requested and feedback passes all checks.
   */
  bool Allow(bool active, uint64_t gyro_age_us, uint64_t euler_age_us,
             uint64_t period_us, bool feedback_ok, float gyro_z, float motor_omega,
             bool imu_finite = true)
  {
    const bool fresh = gyro_age_us <= TIMEOUT_US && euler_age_us <= TIMEOUT_US;
    const bool valid_imu = imu_finite && std::isfinite(gyro_z);
    // RELAX 期间也记录 IMU 启动。清除故障时保留启动记录。
    // Track IMU startup even in RELAX and retain it when clearing a fault.
    if (fresh && valid_imu) imu_started_ = true;

    if (!active)
    {
      fault_ = Fault::NONE;
      unchanged_us_ = 0;
      return false;
    }
    if (fault_ != Fault::NONE) return false;

    if (!fresh)
    {
      // IMU 启动前缺少数据时只等待。启动后任一路超时都锁存故障。
      // Wait for the first valid pair. Once started, latch a timeout on either stream.
      if (!imu_started_) return false;
      fault_ = Fault::IMU_TIMEOUT;
    }
    else if (!feedback_ok || period_us == 0 || period_us > TIMEOUT_US ||
             !valid_imu || !std::isfinite(motor_omega))
    {
      fault_ = Fault::INVALID_FEEDBACK;
    }
    else
    {
      // 电机测相对转速，IMU 测机体角速度。电机转速幅值达到 0.5 rad/s 时，
      // 只累计陀螺仪读数完全不变的时间。
      // The motor measures relative motion and the IMU measures body motion.
      // At motor speeds of at least 0.5 rad/s, count only identical gyro readings.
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

  /**
   * @brief 下发前检查两轴输出，遇到非有限值时锁存故障。
   *        Latch a fault on non-finite output before commanding either motor.
   *
   * @param pit 俯仰轴力矩请求 (N·m)。
   *            Pitch torque request (N·m).
   * @param yaw 偏航轴力矩请求 (N·m)。
   *            Yaw torque request (N·m).
   * @return 两轴输出均为有限值且无锁存故障时返回 true。
   *         True if both outputs are finite and no fault is latched.
   */
  bool CheckOutput(float pit, float yaw)
  {
    if (!std::isfinite(pit) || !std::isfinite(yaw)) fault_ = Fault::INVALID_OUTPUT;
    return fault_ == Fault::NONE;
  }

  /// 上电后是否曾同时收到新鲜且有效的角速度和欧拉角数据。
  /// Whether fresh, valid gyro and Euler data have been seen together since power-on.
  bool HasImuStarted() const { return imu_started_; }

 private:
  Fault fault_ = Fault::NONE;
  bool imu_started_ = false;
  uint32_t unchanged_us_ = 0;  ///< 连续满足冻结条件的时长 (µs)
                               ///< Time continuously meeting the freeze condition (µs)
  float last_gyro_z_ = 0.0f;   ///< 上次参与冻结判定的 Z 轴角速度 (rad/s)
                               ///< Last gyro Z reading used for freeze detection (rad/s)
};
