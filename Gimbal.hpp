#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 云台控制模块：pitch / yaw 两轴的角度环与角速度环闭环控制 / Gimbal control Module with cascaded angle and angular-velocity loops on the pitch and yaw axes
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/Motor
  ref: same-or-dev
- id: QDU-Robomaster/Referee
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "CMD.hpp"
#include "GimbalGuard.hpp"
#include "GimbalKinematics.hpp"
#include "GimbalMbc.hpp"
#if GIMBAL_IDENT_ENABLE
#include "GimbalTuneParam.hpp"
#endif
#include "Motor.hpp"
#include "Referee.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "logger.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

#define UI_GIMBAL_LAYER 3

// Event::Bind allocates forwarding callbacks even for unregistered targets.
#if GIMBAL_IDENT_ENABLE
#define GIMBAL_IDENT_BINDINGS(...) {__VA_ARGS__}
#else
#define GIMBAL_IDENT_BINDINGS(...) {}
#endif

/// 云台最大角速度输入 (rad/s)
/// Maximum angular-velocity input of the gimbal (rad/s)
static constexpr float GIMBAL_YAW_MAX_SPEED = 5.0f;
static constexpr float GIMBAL_PIT_MAX_SPEED = static_cast<float>(LibXR::TWO_PI) * 2.0f;

/**
 * @brief 云台模式事件。
 *        Gimbal mode events.
 */
enum class GimbalEvent : uint8_t
{
  SET_MODE_RELAX,           ///< 放松：失能电机，目标清零
                            ///< Relax: motors disabled, targets cleared
  SET_MODE_COMMON,          ///< 常规控制
                            ///< Normal control
  SET_MODE_AUTOPATROL,      ///< 自动巡逻
                            ///< Automatic patrol
  SET_MODE_LOW_SENSITIVITY,  ///< 低灵敏度：操作员输入乘以 0.1
                            ///< Low sensitivity: operator input scaled by 0.1
  OBS_SW_L_TOP = 0x80, OBS_SW_L_MID, OBS_SW_L_BOT,
  OBS_SW_R_TOP, OBS_SW_R_MID, OBS_SW_R_BOT
};

#if GIMBAL_IDENT_ENABLE
/**
 * @brief SWD 只读诊断。请求使用欧拉角方向，反馈取自电机。
 *        Passive SWD diagnostics. Requests use Euler signs, feedback uses motor signs.
 */
struct Stage1Diag
{
  uint32_t tick_count;
  uint32_t period_us;
  uint32_t period_min_us;
  uint32_t period_max_us;
  uint32_t gyro_interval_us;
  uint32_t gyro_interval_min_us;
  uint32_t gyro_interval_max_us;
  uint32_t euler_interval_us;
  float pit_req;
  float pit_eff;
  float yaw_req;
  float yaw_eff;
  float pit_fb_torque;
  float yaw_fb_torque;
  float pit_motor_abs_angle;
  float yaw_motor_abs_angle;
  float pit_motor_omega;
  float yaw_motor_omega;
  GimbalEvent mode;
  GimbalGuard::Fault guard_fault;
  bool motor_feedback_ok;
  uint8_t ident_state, ident_abort_reason, rc_sw_l, rc_sw_r, ident_flags;
  float safe_pit_lo, safe_pit_hi;
};

extern "C"
{
inline volatile Stage1Diag g_gimbal_stage1_diag{};
}

inline const volatile Stage1Diag& GetStage1Diag() { return g_gimbal_stage1_diag; }
#endif

/**
 * @brief 云台控制模块：pitch / yaw 两轴的角度环与角速度环闭环控制。
 *        Gimbal control Module with cascaded angle and angular-velocity loops on the
 *        pitch and yaw axes.
 */
class Gimbal
{
 public:
  /**
   * @brief 云台配置参数。
   *        Gimbal configuration parameters.
   */
  struct Param
  {
    uint32_t task_stack_depth;  ///< 线程栈深
    ///< Thread stack depth
    LibXR::PID<float>::Param pid_yaw_angle;  ///< yaw 角度环 PID
    ///< Yaw angle-loop PID
    LibXR::PID<float>::Param pid_yaw_omega;  ///< yaw 角速度环 PID
    ///< Yaw angular-velocity-loop PID
    LibXR::PID<float>::Param pid_pit_angle;  ///< pitch 角度环 PID
    ///< Pitch angle-loop PID
    LibXR::PID<float>::Param pid_pit_omega;  ///< pitch 角速度环 PID
    ///< Pitch angular-velocity-loop PID
    float pit_max_angle;  ///< pitch 电机角度上限 (rad)，上下限均为 0 时不限位
    ///< Pitch motor angle upper limit (rad); limiting is disabled when both limits are 0
    float pit_min_angle;  ///< pitch 电机角度下限 (rad)
    ///< Pitch motor angle lower limit (rad)
    float pit_lc;  ///< pitch 质心距离 (m，水平向上为正) 乘以质心重力 (N)
    ///< Pitch center-of-mass distance (m, positive upward from the horizontal) times its
    ///< weight (N)
    float pit_theta;  ///< pitch 质心与重力轴线夹角 (rad)
    ///< Angle between the pitch center of mass and the gravity axis (rad)
    float yaw_k;  ///< yaw 阻尼系数，乘以 yaw 电机角速度
    ///< Yaw damping coefficient, multiplies the yaw motor angular velocity
    float j_pit;  ///< pitch 转动惯量 (kg·m^2)
    ///< Pitch moment of inertia (kg·m^2)
    float j_yaw;  ///< yaw 转动惯量 (kg·m^2)
    ///< Yaw moment of inertia (kg·m^2)
    float pit_zero;  ///< pitch 电机零点 (rad)
    ///< Pitch motor zero point (rad)
    float yaw_zero;  ///< yaw 电机零点 (rad)
    ///< Yaw motor zero point (rad)
    float patrol_range;  ///< 自动巡逻的 pitch 摆动幅度
    ///< Pitch oscillation amplitude of the automatic patrol
    float patrol_omega;  ///< 自动巡逻的角频率，时间以 ms 计 (rad/ms)
    ///< Angular frequency of the automatic patrol, time in ms (rad/ms)
    bool reverse_flag;  ///< pitch 电机角与欧拉角同向为 true
    ///< True when the pitch motor angle and the Euler angle have the same direction
    LibXR::Thread::Priority thread_priority;  ///< 线程优先级
    ///< Thread priority
    const char* euler_topic_name;  ///< 订阅的云台姿态欧拉角 Topic 名称
    ///< Name of the subscribed gimbal Euler angle Topic
    const char* gyro_topic_name;  ///< 订阅的云台角速度 Topic 名称
    ///< Name of the subscribed gimbal angular velocity Topic
    const char* gimbal_cmd_topic_name;  ///< 订阅的云台控制命令 Topic 名称
    ///< Name of the subscribed gimbal command Topic
    GimbalMbc::Param mbc{};  ///< 分轴启用模型控制，未配置的轴沿用串级 PID
  };

  /**
   * @brief 构造 Gimbal，创建控制线程并注册模式事件。
   *        Construct Gimbal, create the control thread and register the mode events.
   *
   * @param cmd 命令模块实例。
   *            Command Module instance.
   * @param motor_pit pitch 轴电机。
   *                  Pitch axis motor.
   * @param motor_yaw yaw 轴电机。
   *                  Yaw axis motor.
   * @param referee Referee 实例指针。
   *                Pointer to a Referee instance.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  Gimbal(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
         const Param& param = {.task_stack_depth = 2048,
                               .pid_yaw_angle = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = true},
                               .pid_yaw_omega = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = true},
                               .pid_pit_angle = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = false},
                               .pid_pit_omega = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = false},
                               .pit_max_angle = 0.0f,
                               .pit_min_angle = 0.0f,
                               .pit_lc = 0.0f,
                               .pit_theta = 0.0f,
                               .yaw_k = 0.0f,
                               .j_pit = 0.0f,
                               .j_yaw = 0.0f,
                               .pit_zero = 0.0f,
                               .yaw_zero = 0.0f,
                               .patrol_range = 0.0f,
                               .patrol_omega = 0.0f,
                               .reverse_flag = false,
                               .thread_priority = LibXR::Thread::Priority::MEDIUM,
                               .euler_topic_name = "ahrs_euler",
                               .gyro_topic_name = "bmi088_gyro",
                               .gimbal_cmd_topic_name = "gimbal_cmd",
                               .mbc = {}})
      : cmd_(cmd),
        pid_yaw_angle_(param.pid_yaw_angle),
        pid_yaw_omega_(param.pid_yaw_omega),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        mbc_(ConfigureMbc(param.mbc)),
        motor_yaw_(&motor_yaw),
        motor_pit_(&motor_pit),
        pit_max_angle_(param.pit_max_angle),
        pit_min_angle_(param.pit_min_angle),
        pit_lc_(param.pit_lc),
        pit_theta_(param.pit_theta),
        yaw_k_(param.yaw_k),
        j_pit_(param.j_pit),
        j_yaw_(param.j_yaw),
        pit_zero_(param.pit_zero),
        yaw_zero_(param.yaw_zero),
        patrol_range_(param.patrol_range),
        patrol_omega_(param.patrol_omega),
        reverse_flag_(param.reverse_flag ? 1.0f : -1.0f),
        euler_topic_name_(param.euler_topic_name),
        gyro_topic_name_(param.gyro_topic_name),
        gimbal_cmd_topic_name_(param.gimbal_cmd_topic_name),
        referee_(referee)
  {
    UNUSED(referee_);
#if GIMBAL_IDENT_ENABLE
    InitTune();
#endif

    thread_.Create(this, ThreadFunc, "GimbalThread", param.task_stack_depth,
                   param.thread_priority);
    auto lost_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->RequestMode(GimbalEvent::SET_MODE_RELAX);
        },
        this);

    auto start_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->RequestMode(GimbalEvent::SET_MODE_RELAX);
        },
        this);

    auto callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          gimbal->RequestMode(static_cast<GimbalEvent>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_ctrl_callback);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, start_ctrl_callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_RELAX), callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_COMMON), callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_AUTOPATROL),
                           callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_LOW_SENSITIVITY),
                           callback);
#if GIMBAL_IDENT_ENABLE
    auto observe = LibXR::Callback<uint32_t>::Create(
        [](bool, Gimbal* self, uint32_t id)
        {
          const auto offset = id - uint32_t(GimbalEvent::OBS_SW_L_TOP);
          auto& sw = offset < 3 ? self->rc_sw_l_ : self->rc_sw_r_;
          sw.store(GimbalIdent::RcSwitch(1 + offset % 3));
          // Retain a flick even if both edges arrive between control ticks.
          self->switch_epoch_.fetch_add(1);
        }, this);
    for (auto id = uint32_t(GimbalEvent::OBS_SW_L_TOP);
         id <= uint32_t(GimbalEvent::OBS_SW_R_BOT); ++id)
      gimbal_event_.Register(id, observe);
#endif
  };

  /**
   * @brief 获取云台模式事件对象，激活 GimbalEvent 对应的事件 ID 即切换模式。
   *        Get the gimbal mode event object; activating the event ID of a GimbalEvent
   *        value switches the mode.
   *
   * @return 云台模式事件对象的引用。
   *         Reference to the gimbal mode event object.
   */
  LibXR::Event& GetEvent() { return gimbal_event_; }

#if GIMBAL_IDENT_ENABLE
  /// @brief 在构造云台前绑定板级存储。 / Bind board storage before construction.
  static void BindTuneRuntime(GimbalTuneMailboxV1* mailbox, GimbalSampleV1* storage,
                              uint32_t capacity, GimbalCaptureRecorder::CleanCache clean)
  {
    tune_mailbox_ = mailbox;
    tune_storage_ = storage;
    tune_capacity_ = capacity;
    tune_clean_ = clean;
  }

  struct TuneStatus
  {
    uint8_t mode, slot, capture, fault;
  };

  struct IdentStatus { uint8_t state, reason; };
  static IdentStatus GetIdentStatus() { return ident_status_.load(); }
  static TuneStatus GetTuneStatus() { return tune_status_.load(); }
  static void RequestTuneStop() { tune_stop_.store(true); }
#endif

 private:
  /**
   * @brief 控制线程函数：订阅命令、姿态与角速度，每 1 ms 执行一轮 Update、ParseCMD 与
   * Control。 Control thread function: subscribes to the command, attitude and angular
   *        velocity Topics and runs Update, ParseCMD and Control every 1 ms.
   *
   * @param gimbal Gimbal 实例指针。
   *               Pointer to the Gimbal instance.
   */
  static void ThreadFunc(Gimbal* gimbal)
  {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> cmd_suber(
        gimbal->gimbal_cmd_topic_name_);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        gimbal->euler_topic_name_);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        gimbal->gyro_topic_name_);
#if GIMBAL_IDENT_ENABLE
    LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD> chassis_suber("chassis_cmd");
    chassis_suber.StartWaiting();
#endif
    cmd_suber.StartWaiting();
    euler_suber.StartWaiting();
    gyro_suber.StartWaiting();

    gimbal->last_online_time_ = LibXR::Timebase::GetMicroseconds();
    auto last_wakeup = LibXR::Timebase::GetMilliseconds();

    while (true)
    {
      if (cmd_suber.Available())
      {
        gimbal->cmd_data_ = cmd_suber.GetData();
#if GIMBAL_IDENT_ENABLE
        gimbal->have_cmd_ = true;
#endif
        cmd_suber.StartWaiting();
      }
#if GIMBAL_IDENT_ENABLE
      if (chassis_suber.Available())
      {
        gimbal->chassis_cmd_ = chassis_suber.GetData();
        gimbal->have_chassis_ = true;
        chassis_suber.StartWaiting();
      }
#endif
      if (euler_suber.Available())
      {
        const auto stamp = euler_suber.GetTimestamp();
#if GIMBAL_IDENT_ENABLE
        if (gimbal->euler_timestamp_us_ != 0)
        {
          const LibXR::MicrosecondTimestamp previous(gimbal->euler_timestamp_us_);
          gimbal->euler_interval_us_ = (stamp - previous).ToMicrosecond();
        }
#endif
        gimbal->euler_timestamp_us_ = stamp;
        gimbal->euler_ = euler_suber.GetData();
        euler_suber.StartWaiting();
      }
      if (gyro_suber.Available())
      {
        // Use the timestamp paired with this sample, not the control thread wakeup.
        const auto stamp = gyro_suber.GetTimestamp();
        gimbal->gyro_data_ = gyro_suber.GetData();
#if GIMBAL_IDENT_ENABLE
        if (gimbal->gyro_timestamp_us_ != 0)
        {
          const LibXR::MicrosecondTimestamp previous(gimbal->gyro_timestamp_us_);
          gimbal->gyro_interval_us_ = (stamp - previous).ToMicrosecond();
        }
#endif
        gimbal->gyro_timestamp_us_ = stamp;
        gyro_suber.StartWaiting();
      }

      gimbal->Update();
      gimbal->Control();
#if GIMBAL_IDENT_ENABLE
      gimbal->TuneTick();
      gimbal->UpdateStage1Diag();
#endif
      LibXR::Thread::SleepUntil(last_wakeup, 1);
    }
  };

  /**
   * @brief 刷新电机反馈与采样间隔，并发布 yaw、pitch 电机相对零点的角度。
   *        Refresh the motor feedback and the sample interval, and publish the yaw and
   *        pitch motor angles relative to their zero points.
   */
  void Update()
  {
    const auto yaw_status = motor_yaw_->Update();
    const auto pit_status = motor_pit_->Update();
    motor_feedback_ok_ =
        yaw_status == LibXR::ErrorCode::OK && pit_status == LibXR::ErrorCode::OK;
    motor_yaw_feedback_ = motor_yaw_->GetFeedback();
    motor_pit_feedback_ = motor_pit_->GetFeedback();

    auto now = LibXR::Timebase::GetMicroseconds();
    const auto period = now - last_online_time_;
    period_us_ = period.ToMicrosecond();
    dt_ = period.ToSecondf();
    this->last_online_time_ = now;

    abs_angle_pit_ = motor_pit_feedback_.abs_angle - pit_zero_;
    abs_angle_yaw_ = motor_yaw_feedback_.abs_angle - yaw_zero_;

    topic_yaw_angle_.Publish(abs_angle_yaw_);
    topic_pit_angle_.Publish(abs_angle_pit_);
  }

  /**
   * @brief 按 CMD 控制模式与云台模式解析命令，更新 yaw、pitch 目标及其导数。
   *        Parse the command according to the CMD control mode and the gimbal mode, and
   *        update the yaw and pitch targets and their derivatives.
   */
  void ParseCMD()
  {
    const bool manual = cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL;
    has_analytic_accel_ = !manual && cmd_.GetAIGimbalStatus();
    if (has_analytic_accel_)
    {
      target_yaw_cmd_ = cmd_data_.yaw;
      target_pit_cmd_ = cmd_data_.pit;
      target_pit_dot_ = cmd_data_.pit_dot;
      target_pit_ddot_ = cmd_data_.pit_ddot;
      target_yaw_dot_ = cmd_data_.yaw_dot;
      target_yaw_ddot_ = cmd_data_.yaw_ddot;
      return;
    }

    ClearDerivatives();
    if (manual)
    {
      const float scale =
          current_mode_ == GimbalEvent::SET_MODE_LOW_SENSITIVITY ? 0.1f : 1.0f;
      target_yaw_cmd_ += cmd_data_.yaw * dt_ * GIMBAL_YAW_MAX_SPEED * scale;
      target_pit_cmd_ += cmd_data_.pit * dt_ * GIMBAL_PIT_MAX_SPEED * scale;
    }
    else if (current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL)
    {
      target_pit_cmd_ -=
          patrol_range_ * (2 / M_PI) *
          asin(sin(patrol_omega_ *
                   (LibXR::Timebase::GetMilliseconds() - patrol_start_time))) /
          1000.0f;
      target_yaw_cmd_ += dt_;
    }
    else
    {
      target_yaw_cmd_ -= cmd_data_.yaw * dt_ * GIMBAL_YAW_MAX_SPEED;
      target_pit_cmd_ += cmd_data_.pit * dt_ * GIMBAL_PIT_MAX_SPEED;
    }
  }

  /**
   * @brief 限制 pitch 目标并计算两轴输出；RELAX 模式下电机
   * Relax，其他模式按电机状态使能、清错或以力矩模式下发。 Clamp the pitch target and
   * compute both axis outputs; in RELAX mode the motors are relaxed, otherwise they are
   * enabled, cleared of errors or sent torque commands depending on their state.
   */
  void Control()
  {
    GimbalEvent requested;
    bool forced_relax;
    mode_sync_.ConsumeOnControlThread(requested, forced_relax);
    // 放松至少占一整拍，下一拍再按最新请求重新使能。
    // Spend a full tick in RELAX. The latest request is retained for the next tick.
    const bool entering_relax = forced_relax && current_mode_ != GimbalEvent::SET_MODE_RELAX;
#if GIMBAL_IDENT_ENABLE
    BeginIdent();
    if (ident_.GetState() != GimbalIdent::State::DISARMED)
    {
      // Suppress normal mode requests through completion and the entire fault latch.
      requested = ident_.TakeoverActive() ? GimbalEvent::SET_MODE_COMMON
                                          : GimbalEvent::SET_MODE_RELAX;
      if (ident_.GetState() == GimbalIdent::State::PRECHECK) ResetControllers();
    }
#endif
    const auto mode = forced_relax ? GimbalEvent::SET_MODE_RELAX : requested;
    const bool ready = FeedbackReady(mode != GimbalEvent::SET_MODE_RELAX);
    // Keep the actual mode relaxed until the IMU starts. ModeSync retains
    // the latest request, so ApplyMode seeds both targets from live angles.
    ApplyMode(feedback_guard_.GetImuState() == GimbalGuard::ImuState::WAITING
                  ? GimbalEvent::SET_MODE_RELAX
                  : mode);
#if GIMBAL_IDENT_ENABLE
    if (ident_.GetState() != GimbalIdent::State::DISARMED)
    {
      ident_in_.sensor_ready = ready;
      ident_in_.guard_fault = uint8_t(feedback_guard_.GetFault());
      CheckInterlocks(forced_relax);
      const auto& out = ident_.Step(ident_in_);
      if (out.force_relax || !out.override_motors || !ready)
      {
        RelaxIdent();
        return;
      }
      const auto& ref = out.ref;
      target_pit_cmd_ = ref.pit_ref;
      target_yaw_cmd_ = ref.yaw_ref_unwrapped;
      target_pit_dot_ = ref.pit_dot;
      target_yaw_dot_ = ref.yaw_dot;
      target_pit_ddot_ = ref.pit_ddot;
      target_yaw_ddot_ = ref.yaw_ddot;
      has_analytic_accel_ = ref.has_analytic_accel;
    }
    else
#endif
    {
      if (!ready)
      {
        StopControl(entering_relax);
        return;
      }
      ParseCMD();
    }
    this->torque_ = -this->pit_lc_ * sinf(euler_.Pitch() + this->pit_theta_);
    float out_pit = 0.0f;
    float out_yaw = 0.0f;

#if GIMBAL_IDENT_ENABLE
    const float original_pit = target_pit_cmd_;
#endif
    PitchLimit(target_pit_cmd_, euler_.Pitch(), motor_pit_feedback_.abs_angle,
               pit_max_angle_, pit_min_angle_, reverse_flag_);
#if GIMBAL_IDENT_ENABLE
    if (ident_.Active() && target_pit_cmd_ != original_pit)
    {
      ident_.Abort(GimbalIdent::AbortReason::SOFT_LIMIT);
      RelaxIdent();
      return;
    }
#endif
    Solve(out_pit, out_yaw, target_pit_cmd_, target_yaw_cmd_, dt_);
    const float eff_pit = GimbalKinematics::ComputeEffectiveTorque(
        out_pit, motor_pit_feedback_.state, motor_pit_feedback_.temp);
    const float eff_yaw = GimbalKinematics::ComputeEffectiveTorque(
        out_yaw, motor_yaw_feedback_.state, motor_yaw_feedback_.temp);
    const Motor::MotorCmd yaw_motor_cmd{.mode = Motor::ControlMode::MODE_TORQUE,
                                        .torque = eff_yaw};
    const Motor::MotorCmd pit_motor_cmd{.mode = Motor::ControlMode::MODE_TORQUE,
                                        .torque = eff_pit * reverse_flag_};

    auto motor_control =
        [&](Motor* motor, const Motor::Feedback& fb, const Motor::MotorCmd& cmd)
    {
      if (fb.state == 0)
      {
        motor->Enable();
      }
      else if (fb.state != 0 and fb.state != 1)
      {
        motor->ClearError();
      }
      else
      {
        motor->Control(cmd);
      }
    };

    // 计算期间也可能失联。 / A loss of control may arrive during Solve().
#if GIMBAL_IDENT_ENABLE
    if (ident_.Active())
    {
      CheckInterlocks(mode_sync_.HasPendingRelax());
      if (!feedback_guard_.CheckOutput(out_pit, out_yaw))
        ident_.Abort(GimbalIdent::AbortReason::SENSOR_GUARD);
      if (!ident_.TakeoverActive())
      {
        RelaxIdent();
        return;
      }
    }
    else
#endif
    if (current_mode_ == GimbalEvent::SET_MODE_RELAX || mode_sync_.HasPendingRelax() ||
        !feedback_guard_.CheckOutput(out_pit, out_yaw))
    {
      StopControl();
      return;
    }
    motor_control(motor_pit_, motor_pit_feedback_, pit_motor_cmd);
    motor_control(motor_yaw_, motor_yaw_feedback_, yaw_motor_cmd);
#if GIMBAL_IDENT_ENABLE
    pit_limited_ = target_pit_cmd_ != original_pit;
    control_active_ = true;
    last_pit_req_ = out_pit;
    last_yaw_req_ = out_yaw;
    last_pit_eff_ = eff_pit;
    last_yaw_eff_ = eff_yaw;
#endif
    if (mbc_ready_)
    {
      mbc_.Applied(eff_pit, eff_yaw);
    }
  }

  CMD& cmd_;
  LibXR::PID<float> pid_yaw_angle_;
  LibXR::PID<float> pid_yaw_omega_;
  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  GimbalMbc mbc_;
  GimbalGuard feedback_guard_;
  uint64_t period_us_ = 0;
  bool mbc_ready_ = false;
  bool motor_feedback_ok_ = false;
  uint64_t euler_timestamp_us_ = 0;
  Motor* motor_yaw_;
  Motor* motor_pit_;
  float torque_;

  Motor::Feedback motor_yaw_feedback_;
  Motor::Feedback motor_pit_feedback_;

  CMD::GimbalCMD cmd_data_;
  Eigen::Matrix<float, 3, 1> gyro_data_ = Eigen::Matrix<float, 3, 1>::Zero();
  uint64_t gyro_timestamp_us_ = 0;
#if GIMBAL_IDENT_ENABLE
  uint32_t gyro_interval_us_ = 0;
  uint32_t euler_interval_us_ = 0;
  float last_pit_req_ = 0.0f;
  float last_yaw_req_ = 0.0f;
  float last_pit_eff_ = 0.0f;
  float last_yaw_eff_ = 0.0f;
#endif
  LibXR::EulerAngle<float> euler_;

  LibXR::Event gimbal_event_;
  GimbalModeSync<GimbalEvent> mode_sync_;
  bool has_analytic_accel_ = false;
  GimbalEvent current_mode_ = GimbalEvent::SET_MODE_RELAX;

  LibXR::Topic topic_yaw_angle_ = LibXR::Topic::CreateTopic<float>("yawmotor_angle");
  LibXR::Topic topic_pit_angle_ = LibXR::Topic::CreateTopic<float>("pitchmotor_angle");

  float pit_max_angle_ = 0.0f;
  float pit_min_angle_ = 0.0f;
  float pit_lc_ = 0.0f;
  float pit_theta_ = 0.0f;
  float yaw_k_ = 0.0f;
  float target_yaw_dot_ = 0.0f;
  float target_yaw_ddot_ = 0.0f;
  float target_pit_dot_ = 0.0f;
  float target_pit_ddot_ = 0.0f;
  float j_pit_ = 0.0f;
  float j_yaw_ = 0.0f;
  LibXR::CycleValue<float> pit_zero_ = 0.0f;
  LibXR::CycleValue<float> yaw_zero_ = 0.0f;
  float patrol_range_ = 0.0f;
  float patrol_omega_ = 0.0f;
  float target_pit_cmd_ = 0.0f;
  LibXR::CycleValue<float> target_yaw_cmd_ = 0.0f;
  float abs_angle_yaw_ = 0.0f;
  float abs_angle_pit_ = 0.0f;
  float last_pit_omega_ = 0.0f;
  float last_yaw_omega_ = 0.0f;
#if GIMBAL_YAW_OMEGA_TEST
  // Watch 直接写入有符号目标角速度 (rad/s)，上电和测试结束时均为零。
  volatile float yaw_test_omega_ = 0.0f;
  LibXR::MillisecondTimestamp yaw_test_start_ = 0;
#endif
  float reverse_flag_ = 1.0f;
  LibXR::MillisecondTimestamp patrol_start_time = 0.0f;
  float dt_ = 0.0f;
  LibXR::MicrosecondTimestamp last_online_time_;
  const char* euler_topic_name_;
  const char* gyro_topic_name_;
  const char* gimbal_cmd_topic_name_;
  Referee* referee_;
  LibXR::Thread thread_;

  static GimbalMbc::Param ConfigureMbc(GimbalMbc::Param p)
  {
#if GIMBAL_YAW_OMEGA_TEST
    if (p.enable_yaw)
    {
      XR_LOG_WARN("Gimbal: Yaw speed test overrides Yaw MBC");
      p.enable_yaw = false;
    }
#endif
    if ((p.enable_pit || p.enable_yaw) && !GimbalMbc::Valid(p))
    {
      XR_LOG_ERROR("Gimbal: invalid MBC parameters, using PID");
      p.enable_pit = p.enable_yaw = false;
    }
    return p;
  }

  bool FeedbackReady(bool active)
  {
    const auto age_us = [&](uint64_t stamp) -> uint64_t
    {
      if (stamp == 0) return UINT64_MAX;
      return (last_online_time_ - LibXR::MicrosecondTimestamp(stamp)).ToMicrosecond();
    };
    const bool imu_finite = std::isfinite(euler_.Pitch()) && std::isfinite(euler_.Yaw()) &&
                            std::isfinite(gyro_data_.y());
    bool valid = motor_feedback_ok_ && std::isfinite(abs_angle_pit_);
#if GIMBAL_IDENT_ENABLE
    // Validate feedback also during motor-free rehearsal and double-top takeover.
    if (ident_.Active())
    {
      active = true;
      // The GM6020 driver can return OK before its first decoded CAN frame.
      const auto healthy = [](const Motor::Feedback& fb)
      {
        return fb.state == 1 && std::isfinite(fb.temp) &&
               fb.temp <= GimbalKinematics::GM6020_OVER_TEMP_C &&
               std::isfinite(fb.omega) && std::isfinite(fb.abs_angle);
      };
      valid = valid && healthy(motor_pit_feedback_) && healthy(motor_yaw_feedback_);
    }
#endif
    return feedback_guard_.Allow(active, age_us(gyro_timestamp_us_),
                                 age_us(euler_timestamp_us_), period_us_, valid,
                                 gyro_data_.z(), motor_yaw_feedback_.omega, imu_finite);
  }

#if GIMBAL_IDENT_ENABLE
  inline static GimbalTuneMailboxV1* tune_mailbox_ = nullptr;
  inline static GimbalSampleV1* tune_storage_ = nullptr;
  inline static uint32_t tune_capacity_ = 0;
  inline static GimbalCaptureRecorder::CleanCache tune_clean_ = nullptr;
  inline static std::atomic<bool> tune_stop_{false};
  inline static std::atomic<TuneStatus> tune_status_{};
  inline static std::atomic<IdentStatus> ident_status_{};
  static_assert(std::atomic<GimbalIdent::RcSwitch>::is_always_lock_free);
  std::atomic<GimbalIdent::RcSwitch> rc_sw_l_{}, rc_sw_r_{};
  std::atomic<uint32_t> switch_epoch_{0};
  uint32_t armed_epoch_ = 0;
  CMD::ChassisCMD chassis_cmd_{};
  bool have_cmd_ = false, have_chassis_ = false, stop_requested_ = false;
  GimbalIdent ident_;
  GimbalIdent::Input ident_in_{};
  GimbalParamSlots slots_;
  GimbalCaptureRecorder capture_{tune_storage_, tune_capacity_, tune_clean_};
  GimbalMailboxProcessor processor_{tune_mailbox_, slots_, capture_, ident_};
  bool tune_ready_ = false;
  bool pit_limited_ = false;
  bool control_active_ = false;

  void ReadRc()
  {
    auto& in = ident_in_;
    in.rc_online = cmd_.Online() && have_cmd_ && have_chassis_;
    in.ctrl_op_mode = cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL;
    in.sw_l = rc_sw_l_.load();
    in.sw_r = rc_sw_r_.load();
    in.right_stick_yaw = have_cmd_ ? cmd_data_.yaw : 0;
    in.right_stick_pit = have_cmd_ ? cmd_data_.pit : 0;
    in.left_stick_x = chassis_cmd_.x;
    in.left_stick_y = chassis_cmd_.y;
    in.wheel_z = chassis_cmd_.z;
  }

  void BeginIdent()
  {
    const auto epoch = switch_epoch_.load();
    ReadRc();
    auto& in = ident_in_;
    if (tune_ready_)
      processor_.Begin(uint32_t(last_online_time_), uint8_t(current_mode_), in,
                       [this](const auto& p) { ApplyTune(p); });
    if (ident_.GetState() == GimbalIdent::State::PRECHECK) armed_epoch_ = epoch;
    stop_requested_ = tune_stop_.exchange(false);
    if (stop_requested_) ident_.RequestHostAbort();

    in.euler_pit = euler_.Pitch();
    in.euler_yaw = euler_.Yaw();
    in.gyro_y = gyro_data_.y();
    in.gyro_z = gyro_data_.z();
    in.last_pit_eff = last_pit_eff_;
    in.last_yaw_eff = last_yaw_eff_;
    in.dt = dt_;
    const float margin = ident_.Active() ? ident_.Config().pit_margin_rad : 0.05f;
    const auto bound = [&](float limit)
    {
      const LibXR::CycleValue<float> angle(limit);
      return in.euler_pit + (angle - motor_pit_feedback_.abs_angle) / reverse_flag_;
    };
    const float a = bound(pit_min_angle_), b = bound(pit_max_angle_);
    in.safe_pit_lo = std::min(a, b) + margin;
    in.safe_pit_hi = std::max(a, b) - margin;
    // Reject the long arc when the two shortest differences straddle +/-pi.
    if (std::abs(a - b) >= std::numbers::pi_v<float>) in.safe_pit_hi = in.safe_pit_lo;
  }

  void CheckInterlocks(bool relax_event)
  {
    if (!ident_.Active()) return;
    ReadRc();
    const auto rc_fault = ident_.CheckRc(ident_in_);
    if (rc_fault != GimbalIdent::AbortReason::NONE) ident_.Abort(rc_fault);
    if (switch_epoch_.load() != armed_epoch_)
      ident_.Abort(GimbalIdent::AbortReason::SWITCH_CHANGED);
    if (relax_event) ident_.Abort(GimbalIdent::AbortReason::RC_OFFLINE);
    if (tune_stop_.load()) ident_.RequestHostAbort();
  }

  void RelaxIdent()
  {
    ApplyMode(GimbalEvent::SET_MODE_RELAX);
    StopControl();
    // Discard any stale manual enable, including a switch flick that killed the run.
    if (!ident_.Active()) mode_sync_.RequestMode(GimbalEvent::SET_MODE_RELAX, false);
  }

  /// @brief 保留 YAML 的全局增益与角度环周期设置。 / Keep YAML gain and cycle settings.
  void InitTune()
  {
    if (!tune_mailbox_) return;
    GimbalTuneParamV1 p{};
    p.pit_ang_p = pid_pit_angle_.P();
    p.pit_ang_out_limit = pid_pit_angle_.OutLimit();
    p.pit_omg_p = pid_pit_omega_.P();
    p.pit_omg_i = pid_pit_omega_.I();
    p.pit_omg_d = pid_pit_omega_.D();
    p.pit_omg_i_limit = pid_pit_omega_.ILimit();
    p.pit_omg_out_limit = pid_pit_omega_.OutLimit();
    p.yaw_ang_p = pid_yaw_angle_.P();
    p.yaw_ang_out_limit = pid_yaw_angle_.OutLimit();
    p.yaw_omg_p = pid_yaw_omega_.P();
    p.yaw_omg_i = pid_yaw_omega_.I();
    p.yaw_omg_d = pid_yaw_omega_.D();
    p.yaw_omg_i_limit = pid_yaw_omega_.ILimit();
    p.yaw_omg_out_limit = pid_yaw_omega_.OutLimit();
    p.pit_lc = pit_lc_;
    p.pit_theta = pit_theta_;
    p.yaw_k = yaw_k_;
    p.j_pit = j_pit_;
    p.j_yaw = j_yaw_;
    p.SetMbc(mbc_.GetParam());
    tune_ready_ = slots_.InitFactory(p);
    if (tune_ready_) ApplyTune(slots_.Active());
  }

  void ApplyTune(const GimbalTuneParamV1& p)
  {
    auto model = p.ToMbc();
    // 两轴均关闭时 ApplyParam 仍校验公共字段。 / Supply inert defaults for PID-only mode.
    if (!model.enable_pit && !model.enable_yaw)
    {
      if (model.fric_eps <= 0) model.fric_eps = 0.15f;
      if (model.base_tau < 0) model.base_tau = 0;
    }
    mbc_.ApplyParam(model, false, 0, 0, 0);
    pid_pit_angle_.SetP(p.pit_ang_p);
    pid_pit_angle_.SetOutLimit(p.pit_ang_out_limit);
    pid_pit_omega_.SetP(p.pit_omg_p);
    pid_pit_omega_.SetI(p.pit_omg_i);
    pid_pit_omega_.SetD(p.pit_omg_d);
    pid_pit_omega_.SetILimit(p.pit_omg_i_limit);
    pid_pit_omega_.SetOutLimit(p.pit_omg_out_limit);
    pid_yaw_angle_.SetP(p.yaw_ang_p);
    pid_yaw_angle_.SetOutLimit(p.yaw_ang_out_limit);
    pid_yaw_omega_.SetP(p.yaw_omg_p);
    pid_yaw_omega_.SetI(p.yaw_omg_i);
    pid_yaw_omega_.SetD(p.yaw_omg_d);
    pid_yaw_omega_.SetILimit(p.yaw_omg_i_limit);
    pid_yaw_omega_.SetOutLimit(p.yaw_omg_out_limit);
    pit_lc_ = p.pit_lc;
    pit_theta_ = p.pit_theta;
    yaw_k_ = p.yaw_k;
    j_pit_ = p.j_pit;
    j_yaw_ = p.j_yaw;
    ResetControllers();  // 首次使能时重置 ESO。 / Reset ESO on the next active tick.
  }

  /// @brief 只采样本拍已有的输出。 / Observe the completed tick without driving motors.
  GimbalSampleV1 TuneSample(bool heartbeat) const
  {
    using F = GimbalSampleV1;
    uint16_t flags = 0;
    if (control_active_) flags |= F::ACTIVE;
    // 控制器先限幅，再经过驱动限幅。 / Detect controller and driver saturation.
    const auto& model = mbc_.GetParam();
    const auto saturated = [](float request, float effective, bool enabled, float limit,
                              const LibXR::PID<float>& pid)
    {
      if (request != effective) return true;
      return enabled ? std::abs(request) >= limit
                     : std::abs(pid.LastOutput()) >= pid.OutLimit();
    };
    if (control_active_ && saturated(last_pit_req_, last_pit_eff_, model.enable_pit,
                                     model.pit_torque_max, pid_pit_omega_))
    {
      flags |= F::PIT_SAT;
    }
    if (control_active_ && saturated(last_yaw_req_, last_yaw_eff_, model.enable_yaw,
                                     model.yaw_torque_max, pid_yaw_omega_))
    {
      flags |= F::YAW_SAT;
    }
    if (pit_limited_) flags |= F::PIT_LIMIT;
    if (motor_feedback_ok_) flags |= F::MOTOR_OK;
    if (feedback_guard_.GetFault() != GimbalGuard::Fault::NONE) flags |= F::FAULT;
    if (model.enable_pit) flags |= F::MBC_PIT;
    if (model.enable_yaw) flags |= F::MBC_YAW;
    if (heartbeat) flags |= F::HEARTBEAT_OK;
    if (ident_.Active()) flags |= F::IDENT;
    if (ident_.Active() && ident_.DryRun()) flags |= F::DRY_RUN;
    const auto& ref = ident_.GetOutput().ref;
    const uint64_t age = gyro_timestamp_us_ == 0 ? UINT64_MAX :
        (last_online_time_ - LibXR::MicrosecondTimestamp(gyro_timestamp_us_)).ToMicrosecond();
    // Helm 的 pitch 电机反向，reverse_flag_ 为 +1。Decode 仅反转位置与速度。
    // Helm reverses pitch position and velocity in Decode, but leaves torque raw.
    // Map feedback torque into Euler signs here exactly once (-pitch, +yaw).
    return PackSample(
        {.seq = g_gimbal_stage1_diag.tick_count + 1U,
         .control_us = static_cast<uint32_t>(last_online_time_),
         .imu_age_us = age,
         .flags = flags,
         .pit_ref = ident_.Active() ? ref.pit_ref : target_pit_cmd_,
         .yaw_ref = ident_.Active() ? ref.yaw_ref_unwrapped : float(target_yaw_cmd_),
         .pit = euler_.Pitch(),
         .yaw = euler_.Yaw(),
         .gyro_y = gyro_data_.y(),
         .gyro_z = gyro_data_.z(),
         .u_pit_eff = last_pit_eff_,
         .u_yaw_eff = last_yaw_eff_,
         .u_pit_req = last_pit_req_,
         .u_yaw_req = last_yaw_req_,
         .pit_fb_torque = motor_pit_feedback_.torque,
         .yaw_fb_torque = motor_yaw_feedback_.torque,
         .pit_abs_angle = motor_pit_feedback_.abs_angle,
         .yaw_abs_angle = motor_yaw_feedback_.abs_angle,
         .pit_omega_motor = motor_pit_feedback_.omega,
         .yaw_omega_motor = motor_yaw_feedback_.omega,
         .sample_dt_us = period_us_,
         .mode = static_cast<uint8_t>(current_mode_),
         .fault = static_cast<uint8_t>(feedback_guard_.GetFault())},
        -1.0f, 1.0f);
  }

  void TuneTick()
  {
    if (!tune_ready_) return;
    static_assert(uint8_t(GimbalEvent::SET_MODE_RELAX) == 0);
    const auto mode = uint8_t(current_mode_);
    const auto fault = uint8_t(feedback_guard_.GetFault());
    processor_.Finish(
        static_cast<uint32_t>(last_online_time_), mode, fault, ident_in_,
        [this](const auto& p) { ApplyTune(p); },
        [this](bool heartbeat) { return TuneSample(heartbeat); }, stop_requested_);
    ident_status_.store({uint8_t(ident_.GetState()), uint8_t(ident_.Reason())});
    tune_status_.store(
        {mode, uint8_t(slots_.ActiveSlot()), uint8_t(capture_.GetInfo().state), fault});
  }

  /// 包含放松和保护停机拍。 / Include relaxed and faulted ticks.
  void UpdateStage1Diag()
  {
    auto& diag = g_gimbal_stage1_diag;
    const uint32_t period = static_cast<uint32_t>(period_us_);
    diag.period_us = period;
    // 首拍只测到启动耗时。 / The first tick measures startup time only.
    if (diag.tick_count != 0)
    {
      if (diag.tick_count == 1 || period < diag.period_min_us)
      {
        diag.period_min_us = period;
      }
      if (period > diag.period_max_us)
      {
        diag.period_max_us = period;
      }
    }
    diag.gyro_interval_us = gyro_interval_us_;
    if (gyro_interval_us_ != 0 &&
        (diag.gyro_interval_min_us == 0 || gyro_interval_us_ < diag.gyro_interval_min_us))
    {
      diag.gyro_interval_min_us = gyro_interval_us_;
    }
    if (gyro_interval_us_ > diag.gyro_interval_max_us)
    {
      diag.gyro_interval_max_us = gyro_interval_us_;
    }
    diag.euler_interval_us = euler_interval_us_;
    diag.pit_req = last_pit_req_;
    diag.pit_eff = last_pit_eff_;
    diag.yaw_req = last_yaw_req_;
    diag.yaw_eff = last_yaw_eff_;
    diag.pit_fb_torque = motor_pit_feedback_.torque;
    diag.yaw_fb_torque = motor_yaw_feedback_.torque;
    diag.pit_motor_abs_angle = motor_pit_feedback_.abs_angle;
    diag.yaw_motor_abs_angle = motor_yaw_feedback_.abs_angle;
    diag.pit_motor_omega = motor_pit_feedback_.omega;
    diag.yaw_motor_omega = motor_yaw_feedback_.omega;
    diag.mode = current_mode_;
    diag.guard_fault = feedback_guard_.GetFault();
    diag.motor_feedback_ok = motor_feedback_ok_;
    diag.ident_state = uint8_t(ident_.GetState());
    diag.ident_abort_reason = uint8_t(ident_.Reason());
    diag.rc_sw_l = uint8_t(ident_in_.sw_l);
    diag.rc_sw_r = uint8_t(ident_in_.sw_r);
    diag.ident_flags = tune_ready_ ? tune_mailbox_->ident_flags : 0;
    diag.safe_pit_lo = ident_in_.safe_pit_lo;
    diag.safe_pit_hi = ident_in_.safe_pit_hi;
    diag.tick_count = diag.tick_count + 1U;
  }
#endif

  void StopControl(bool disable = false)
  {
    if (disable)
    {
      motor_yaw_->Disable();
      motor_pit_->Disable();
    }
    else
    {
      motor_yaw_->Relax();
      motor_pit_->Relax();
    }
#if GIMBAL_IDENT_ENABLE
    control_active_ = pit_limited_ = false;
    last_pit_req_ = last_yaw_req_ = 0.0f;
    last_pit_eff_ = last_yaw_eff_ = 0.0f;
#endif
    ResetControllers();
  }

  void ResetControllers()
  {
    mbc_ready_ = false;
#if GIMBAL_YAW_OMEGA_TEST
    yaw_test_omega_ = 0.0f;
#endif
    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    pid_yaw_angle_.Reset();
    pid_yaw_omega_.Reset();
    last_pit_omega_ = 0.0f;
    last_yaw_omega_ = 0.0f;
  }

  /**
   * @brief 把 pitch 电机角度上下限换算为欧拉角范围，并限制 pitch 目标；上下限均为 0
   * 时不限位。 Convert the pitch motor angle limits to an Euler angle range and clamp the
   *        pitch target; limiting is disabled when both limits are 0.
   *
   * @param target_pit 目标 pitch 角度 (rad)，被限幅后写回。
   *                   Target pitch angle (rad), clamped in place.
   * @param now_eulr_angle 当前 pitch 欧拉角 (rad)。
   *                       Current pitch Euler angle (rad).
   * @param now_motor_angle 当前 pitch 电机角度 (rad)。
   *                        Current pitch motor angle (rad).
   * @param motor_max 电机角度上限 (rad)。
   *                  Motor angle upper limit (rad).
   * @param motor_min 电机角度下限 (rad)。
   *                  Motor angle lower limit (rad).
   * @param sign 方向符号，电机角与欧拉角同向为 1，反向为 -1。
   *             Direction sign, 1 when the motor angle and the Euler angle have the same
   *             direction, -1 otherwise.
   */
  void PitchLimit(float& target_pit, float now_eulr_angle, float now_motor_angle,
                  float motor_max, float motor_min, float sign)
  {
    if ((motor_max == 0.0f) && (motor_min == 0.0f))
    {
      return;
    };

    LibXR::CycleValue<float> cycle_motor_min(motor_min);
    LibXR::CycleValue<float> cycle_motor_max(motor_max);

    float diff_min = cycle_motor_min - now_motor_angle;
    float diff_max = cycle_motor_max - now_motor_angle;
    float pitch_bound_0 = now_eulr_angle + diff_min / sign;
    float pitch_bound_1 = now_eulr_angle + diff_max / sign;

    float upper_bound = std::max(pitch_bound_0, pitch_bound_1);
    float lower_bound = std::min(pitch_bound_0, pitch_bound_1);
    target_pit = std::clamp(target_pit, lower_bound, upper_bound);
  }

  /**
   * @brief 解算两轴的力矩输出：角度环、角速度环、转动惯量前馈与补偿项。
   *        Solve the torque outputs of both axes: angle loop, angular-velocity loop,
   *        moment-of-inertia feedforward and compensation terms.
   *
   * @param pit_output pitch 轴输出。
   *                   Pitch axis output.
   * @param yaw_output yaw 轴输出。
   *                   Yaw axis output.
   * @param target_pit_angle 目标 pitch 角度 (rad)。
   *                         Target pitch angle (rad).
   * @param target_yaw_angle 目标 yaw 角度 (rad)。
   *                         Target yaw angle (rad).
   * @param dt_ 控制周期 (s)。
   *            Control period (s).
   */
  void Solve(float& pit_output, float& yaw_output, float target_pit_angle,
             const LibXR::CycleValue<float>& target_yaw_angle, float dt_)
  {
    const auto& mbc = mbc_.GetParam();
    const float pit_error = target_pit_angle - euler_.Pitch();
    const float yaw_error = target_yaw_angle - euler_.Yaw();  // CycleValue 最短角差
    if (!mbc.enable_pit)
    {
      const float target_pit_omega =
          pid_pit_angle_.Calculate(pit_error, 0.0f, dt_) + target_pit_dot_;
      const float ff_pit = GimbalKinematics::ComputeInertiaFeedforward(
          target_pit_omega, last_pit_omega_, target_pit_ddot_, has_analytic_accel_, dt_,
          j_pit_);
      const float prev_integral = pid_pit_omega_.GetIntegralError();
      const float fb_pit =
          pid_pit_omega_.Calculate(target_pit_omega, gyro_data_.y(), dt_);
      pit_output = GimbalKinematics::ApplyDriverAntiWindup(
          pid_pit_omega_, prev_integral, ff_pit + fb_pit + torque_);
      last_pit_omega_ = target_pit_omega;
    }
    if (!mbc.enable_yaw)
    {
      yaw_output = SolveYawPid(yaw_error, dt_);
    }
    if (!mbc.enable_pit && !mbc.enable_yaw)
    {
      return;
    }

    if (!mbc_ready_)
    {
      mbc_.Reset(euler_.Pitch(), gyro_data_.y(), gyro_data_.z());
      mbc_ready_ = true;
    }
    const GimbalMbc::Reference ref{.pit_dot = target_pit_dot_,
                                   .pit_ddot = target_pit_ddot_,
                                   .yaw_dot = target_yaw_dot_,
                                   .yaw_ddot = target_yaw_ddot_};
    // Step 仅更新启用的轴，保留另一轴的 PID 输出。重力只补偿一次。
    mbc_.Step(dt_, pit_error, yaw_error, euler_.Pitch(), gyro_data_.y(), gyro_data_.z(),
              reverse_flag_ * abs_angle_pit_, motor_yaw_feedback_.omega, ref, torque_,
              pit_output, yaw_output);
  }

  float SolveYawPid(float yaw_error, float dt_)
  {
#if GIMBAL_YAW_OMEGA_TEST
    // 单独测试速度环，忽略角度环和前馈。仅允许在线手动常规模式。
    (void)yaw_error;
    const float requested = yaw_test_omega_;
    if (!cmd_.Online() || cmd_.GetCtrlMode() != CMD::Mode::CMD_OP_CTRL ||
        current_mode_ != GimbalEvent::SET_MODE_COMMON || !std::isfinite(requested))
    {
      yaw_test_omega_ = 0.0f;
      pid_yaw_omega_.Reset();
      last_yaw_omega_ = 0.0f;
      return 0.0f;
    }
    // 调试器断开后也能结束阶跃。仅改变有效目标才重新计时。
    constexpr uint32_t kStepDurationMs = 2000;
    float target_yaw_omega = std::clamp(requested, -1.0f, 1.0f);
    const auto now = LibXR::Timebase::GetMilliseconds();
    if (target_yaw_omega != last_yaw_omega_)
    {
      yaw_test_start_ = now;
    }
    else if (target_yaw_omega != 0.0f &&
             (now - yaw_test_start_).ToMillisecond() >= kStepDurationMs)
    {
      yaw_test_omega_ = 0.0f;
      target_yaw_omega = 0.0f;
    }
    const float ff_yaw = 0.0f;
#else
    const float target_yaw_omega =
        pid_yaw_angle_.Calculate(yaw_error, 0.0f, dt_) + target_yaw_dot_;
    const float ff_yaw = GimbalKinematics::ComputeInertiaFeedforward(
                             target_yaw_omega, last_yaw_omega_, target_yaw_ddot_,
                             has_analytic_accel_, dt_, j_yaw_) +
                         motor_yaw_feedback_.omega * yaw_k_;
#endif
    // 不得恢复停车或换向时清除的积分。 / Respect CalculateYawRate's integral reset.
    const bool reset_integral =
        std::abs(target_yaw_omega) <= 0.01f || target_yaw_omega * last_yaw_omega_ < 0.0f;
    const float prev_integral = reset_integral ? 0.0f : pid_yaw_omega_.GetIntegralError();
    const float yaw_rate = GimbalKinematics::ProjectYawRate(euler_.Pitch(), gyro_data_.z());
    const float fb_yaw = CalculateYawRate(pid_yaw_omega_, target_yaw_omega,
                                          last_yaw_omega_, yaw_rate, dt_);
    last_yaw_omega_ = target_yaw_omega;
    return GimbalKinematics::ApplyDriverAntiWindup(pid_yaw_omega_, prev_integral,
                                                    ff_yaw + fb_yaw);
  }

  void ClearDerivatives()
  {
    target_yaw_dot_ = 0.0f;
    target_yaw_ddot_ = 0.0f;
    target_pit_dot_ = 0.0f;
    target_pit_ddot_ = 0.0f;
  }

  /// 事件回调只发布请求。 / Callbacks only publish requests.
  void RequestMode(GimbalEvent event)
  {
    mode_sync_.RequestMode(event, event == GimbalEvent::SET_MODE_RELAX);
  }

  /// 仅控制线程切换模式。 / Only the control thread applies transitions.
  void ApplyMode(GimbalEvent gimbal_event)
  {
    if (gimbal_event == current_mode_)
    {
      return;
    };
#if GIMBAL_YAW_OMEGA_TEST
    // 切换模式时丢弃旧指令，避免重新使能后继续转动。
    yaw_test_omega_ = 0.0f;
#endif
    // SET_MODE_COMMON 与 SET_MODE_LOW_SENSITIVITY 之间切换时保持目标与 PID 状态
    if ((current_mode_ == GimbalEvent::SET_MODE_COMMON &&
         gimbal_event == GimbalEvent::SET_MODE_LOW_SENSITIVITY) ||
        (current_mode_ == GimbalEvent::SET_MODE_LOW_SENSITIVITY &&
         gimbal_event == GimbalEvent::SET_MODE_COMMON))
    {
      current_mode_ = gimbal_event;
      return;
    }
    current_mode_ = gimbal_event;
    ClearDerivatives();
    has_analytic_accel_ = false;
    if (current_mode_ == GimbalEvent::SET_MODE_RELAX)
    {
      target_pit_cmd_ = 0.0f;
      target_yaw_cmd_ = 0.0f;
      // StopControl() resets the controllers on a normal relaxed tick.
      return;
    }
    ResetControllers();
    target_pit_cmd_ = euler_.Pitch();
    target_yaw_cmd_ = euler_.Yaw();
    if (current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL)
    {
      patrol_start_time = LibXR::Timebase::GetMilliseconds();
    }
  }
};
