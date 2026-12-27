#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 底盘抬升、姿态调平与受阻重试控制框架 / Chassis lift, attitude-leveling and blocked-motion retry scaffold
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/Motor
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

#include "CMD.hpp"
#include "LiftClimb.hpp"
#include "Motor.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

// 单独使用 Lift 的工程可以不安装底盘模块 / Optional on standalone lift builds.
#if __has_include("ChassisMotion.hpp")
#include "ChassisMotion.hpp"
#endif

/**
 * @brief 抬升模式、前轴预设与后轴端点动作事件，在 GetEvent() 上注册。
 *        Lift mode, front preset and rear endpoint-action events on GetEvent().
 */
enum class LiftEvent : uint8_t
{
  SET_MODE_RELAX,        ///< 放松 / Relax
  SET_MODE_AUTOBALANCE,  ///< 启用或重试后轴调平 / Enable or retry rear-axis leveling
  FRONT_DEPLOY,          ///< 前轴下拨到预设位置 / Deploy the front axis to its preset
  FRONT_RETRACT,         ///< 前轴收起到预设位置 / Retract the front axis to its preset
  REAR_DEPLOY,          ///< 后轴向下降端点运动 / Move the rear axis toward the lower stop
  REAR_RETRACT,         ///< 后轴收起 / Retract rear axis
  SET_MODE_FRONT_ONLY,  ///< 前轴测试，后轴零电流 / Front test, rear current off
  START_CLIMB,          ///< 自动上台阶 / Start climb via ControlBridge
};

/**
 * @brief 两个前轴电机、一个后轴电机的事件驱动抬升控制框架。
 *        Event-driven lift scaffold with two front motors and one rear motor.
 * @note 两个前轴引用相同表示单前轴，只使用左轴配置。
 *       Passing the same front motor twice selects a single axis with left settings.
 */
class Lift
{
 public:
  enum class Mode : uint8_t
  {
    RELAX,        ///< 放松 / Relax
    AUTOBALANCE,  ///< 自动调平，允许独立升降动作 / Leveling with independent axis actions
    FRONT_ONLY,   ///< 仅前轴，后轴放松 / Front only, rear relaxed
  };

  /**
   * @brief 抬升配置，角度单位 rad；前轴预设与限位相对配置零点，后轴无需回零。
   *        Lift parameters in rad. Front presets and limits use configured offsets;
   *        rear leveling and endpoint actions do not require homing.
   */
  struct Param
  {
    uint32_t task_stack_depth;                      ///< 线程栈深 / Thread stack depth
    LibXR::PID<float>::Param pid_front_left_angle;  ///< 左前位置环 / Front-left position
    LibXR::PID<float>::Param pid_front_left_omega;  ///< 左前速度环 / Front-left speed
    LibXR::PID<float>::Param
        pid_front_right_angle;  ///< 右前位置环 / Front-right position
    LibXR::PID<float>::Param pid_front_right_omega;  ///< 右前速度环 / Front-right speed
    LibXR::PID<float>::Param pid_back_angle;         ///< 后轴位置环 / Rear position loop
    LibXR::PID<float>::Param pid_back_omega;         ///< 后轴速度环 / Rear speed
    LibXR::PID<float>::Param pid_balance;            ///< 车体 pitch 调平环 / Body pitch

    float front_left_max_angle;   ///< 左前软上限 / Front-left upper soft limit
    float front_left_min_angle;   ///< 左前软下限 / Front-left lower soft limit
    float front_right_max_angle;  ///< 右前软上限 / Front-right upper soft limit
    float front_right_min_angle;  ///< 右前软下限 / Front-right lower soft limit
    float front_left_zero;        ///< 左前位置零点 / Front-left position zero
    float front_right_zero;       ///< 右前位置零点 / Front-right position zero

    float front_left_deploy_angle;    ///< 左前下拨预设 / Front-left deployment preset
    float front_left_retract_angle;   ///< 左前收起预设 / Front-left retraction preset
    float front_right_deploy_angle;   ///< 右前下拨预设 / Front-right deployment preset
    float front_right_retract_angle;  ///< 右前收起预设 / Front-right retraction preset
    bool reverse_flag;        ///< 后轴角度与 pitch 同向为 true / Rear angle follows pitch
    float back_deploy_omega;  ///< 有符号下拨速度 / Signed deploy speed (rad/s)
    float back_block_speed_threshold;   ///< 受阻低速阈值，rad/s；0 关闭检测 / Low speed
                                        ///< threshold; 0 disables
    float back_block_torque_threshold;  ///< 电机侧扭矩阈值，N·m；0 关闭检测 / Motor
                                        ///< torque threshold; 0 disables

    LibXR::Thread::Priority thread_priority;  ///< 线程优先级 / Thread priority
    const char* euler_topic_name;  ///< 底盘欧拉角 Topic / Chassis Euler angle Topic
    const char* gyro_topic_name;   ///< 底盘角速度 Topic / Chassis angular velocity Topic
    LiftClimb::Param climb{};
  };

  /**
   * @brief 保存配置、注册抬升与 CMD 上下线事件，最后启动控制线程。
   *        Store parameters, register lift and CMD link events, then start the thread.
   * @param cmd 命令模块，提供上下线事件 / Command Module providing link events
   * @param front_left_motor 左前 DM 电机 / Front-left DM motor
   * @param front_right_motor 右前 DM 电机 / Front-right DM motor
   * @param back_motor 后轴 RM 电机 / Rear RM motor
   * @param param 抬升配置参数 / Lift parameters
   */
  Lift(CMD& cmd, Motor& front_left_motor, Motor& front_right_motor, Motor& back_motor,
       const Param& param = {.task_stack_depth = 2048,
                             .pid_front_left_angle = {},
                             .pid_front_left_omega = {},
                             .pid_front_right_angle = {},
                             .pid_front_right_omega = {},
                             .pid_back_angle = {},
                             .pid_back_omega = {},
                             .pid_balance = {},
                             .front_left_max_angle = 0.0f,
                             .front_left_min_angle = 0.0f,
                             .front_right_max_angle = 0.0f,
                             .front_right_min_angle = 0.0f,
                             .front_left_zero = 0.0f,
                             .front_right_zero = 0.0f,
                             .front_left_deploy_angle = 0.0f,
                             .front_left_retract_angle = 0.0f,
                             .front_right_deploy_angle = 0.0f,
                             .front_right_retract_angle = 0.0f,
                             .reverse_flag = false,
                             .back_deploy_omega = 0.0f,
                             .back_block_speed_threshold = 0.0f,
                             .back_block_torque_threshold = 0.0f,
                             .thread_priority = LibXR::Thread::Priority::MEDIUM,
                             .euler_topic_name = "chassis_euler",
                             .gyro_topic_name = "chassis_gyro",
                             .climb = {}})
      : param_(param),
        front_left_motor_(&front_left_motor),
        front_right_motor_(&front_right_motor == &front_left_motor ? nullptr
                                                                   : &front_right_motor),
        back_motor_(&back_motor),
        pid_front_left_angle_(LinearPositionParam(param.pid_front_left_angle)),
        pid_front_left_omega_(param.pid_front_left_omega),
        pid_front_right_angle_(LinearPositionParam(param.pid_front_right_angle)),
        pid_front_right_omega_(param.pid_front_right_omega),
        pid_back_angle_(param.pid_back_angle),
        pid_back_omega_(param.pid_back_omega),
        pid_balance_(param.pid_balance)
  {
    auto callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Lift* lift, uint32_t event_id)
        {
          UNUSED(in_isr);
          lift->EventHandler(static_cast<LiftEvent>(event_id));
        },
        this);

    lift_event_.Register(static_cast<uint32_t>(LiftEvent::SET_MODE_RELAX), callback);
    lift_event_.Register(static_cast<uint32_t>(LiftEvent::SET_MODE_AUTOBALANCE),
                         callback);
    lift_event_.Register(static_cast<uint32_t>(LiftEvent::SET_MODE_FRONT_ONLY), callback);
    lift_event_.Register(static_cast<uint32_t>(LiftEvent::FRONT_DEPLOY), callback);
    lift_event_.Register(static_cast<uint32_t>(LiftEvent::FRONT_RETRACT), callback);
    lift_event_.Register(static_cast<uint32_t>(LiftEvent::REAR_DEPLOY), callback);
    lift_event_.Register(static_cast<uint32_t>(LiftEvent::REAR_RETRACT), callback);
    if (ClimbEnabled())
      lift_event_.Register(static_cast<uint32_t>(LiftEvent::START_CLIMB), callback);

    auto link_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Lift* lift, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          lift->EventHandler(LiftEvent::SET_MODE_RELAX);
        },
        this);
    cmd.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, link_callback);
    cmd.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, link_callback);

    thread_.Create(this, ThreadFunc, "LiftThread", param.task_stack_depth,
                   param.thread_priority);
  }

  /**
   * @brief 订阅底盘姿态与角速度，每 2 ms 刷新反馈、处理请求并调用控制入口。
   *        Subscribe to chassis attitude and angular velocity, then update feedback,
   *        process requests and call the control entry every 2 ms.
   */
  static void ThreadFunc(Lift* lift)
  {
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        lift->param_.euler_topic_name);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        lift->param_.gyro_topic_name);
    euler_suber.StartWaiting();
    gyro_suber.StartWaiting();

#if __has_include("ChassisMotion.hpp")
    std::optional<ClimbTopics> motion;
    if (lift->ClimbEnabled()) motion.emplace();
#endif
    auto last_wakeup = LibXR::Timebase::GetMilliseconds();
    lift->last_update_time_ = LibXR::Timebase::GetMicroseconds();
    while (true)
    {
      if (euler_suber.Available())
      {
        lift->euler_ = euler_suber.GetData();
        lift->euler_age_ = 0.0f;
        euler_suber.StartWaiting();
      }
      if (gyro_suber.Available())
      {
        lift->gyro_data_ = gyro_suber.GetData();
        gyro_suber.StartWaiting();
      }

#if __has_include("ChassisMotion.hpp")
      if (motion) motion->Read(lift->drive_);
#endif
      lift->Update();
      lift->ProcessEvents();
      lift->Control();
#if __has_include("ChassisMotion.hpp")
      if (motion)
        motion->Publish(lift->climb_.Active(), lift->param_.climb.speed,
                        lift->last_update_time_);
#endif
      LibXR::Thread::SleepUntil(last_wakeup, 2);
    }
  }

  /// 获取事件对象，供 EventBinder 绑定 / Event object for EventBinder bindings
  LibXR::Event& GetEvent() { return lift_event_; }

  // The bridge may retry on the next fresh snapshot if a request is pending.
  // Success means accepted by this queue, not that the motion has finished.
  bool TryRequest(LiftEvent event) { return EventHandler(event, true); }

 private:
#if __has_include("ChassisMotion.hpp")
  bool ClimbEnabled() const { return param_.climb.enabled; }

  struct ClimbTopics
  {
    using Feedback = ChassisMotion::Feedback;
    using AutoCmd = ChassisMotion::AutoCmd;
    LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD> op{"chassis_cmd"};
    LibXR::Topic::ASyncSubscriber<Feedback> feedback{
        LibXR::Topic::FindOrCreate<Feedback>(ChassisMotion::FEEDBACK_TOPIC)};
    LibXR::Topic command{
        LibXR::Topic::FindOrCreate<AutoCmd>(ChassisMotion::AUTO_CMD_TOPIC)};

    ClimbTopics()
    {
      op.StartWaiting();
      feedback.StartWaiting();
    }

    void Read(LiftClimb::Drive& drive)
    {
      if (op.Available())
      {
        drive.y = op.GetData().y;
        drive.cmd_time = op.GetTimestamp();
        op.StartWaiting();
      }
      if (feedback.Available())
      {
        const auto& data = feedback.GetData();
        drive.feedback_time = feedback.GetTimestamp();
        drive.left = data.wheel_torque[Feedback::REAR_LEFT];
        drive.right = data.wheel_torque[Feedback::REAR_RIGHT];
        drive.valid = data.available;
        feedback.StartWaiting();
      }
    }

    // 持续发布释放状态，防止订阅者错过退出当拍 / Repeat release while idle.
    void Publish(bool active, float speed, LibXR::MicrosecondTimestamp stamp)
    {
      AutoCmd data{.active = active, .vy = active ? speed : 0.0f};
      command.Publish(data, stamp);
    }
  };
#else
  bool ClimbEnabled() const { return false; }
#endif

  static LibXR::PID<float>::Param LinearPositionParam(LibXR::PID<float>::Param param)
  {
    // Treat the calibrated front travel as linear, including strokes longer than pi.
    param.cycle = false;
    return param;
  }

  enum class Preset : uint8_t
  {
    NONE,
    DEPLOY,   ///< 下拨到预设位置 / Deploy to preset
    RETRACT,  ///< 收起到预设位置 / Retract to preset
  };

  enum class FrontState : uint8_t
  {
    IDLE,
    ENABLING,
    RUNNING,
    RECOVERING,
  };

  /// 后轴内部动作；受阻暂停另用标志表示 / Rear action; blocking is a separate flag
  enum class BackAction : uint8_t
  {
    IDLE,         ///< 无动作请求 / No action requested
    AUTOBALANCE,  ///< 姿态环生成速度目标 / Attitude loop generates a speed target
    DEPLOY,       ///< 向下降端点运动 / Move toward the lower stop
    RETRACT,      ///< 向收起端点运动 / Move toward the upper stop
  };

  struct PendingEvents
  {
    bool mode_requested = false;
    Mode mode = Mode::RELAX;
    Preset front = Preset::NONE;
    Preset back = Preset::NONE;
    bool start_climb = false;
  };

  /**
   * @brief 在线程上下文记录请求；同一轴保留最新请求，放松优先。
   *        Record requests in thread context; keep the latest per axis, with relax
   *        taking priority. Motor operations are deferred to the control thread.
   */
  bool EventHandler(LiftEvent event, bool require_free = false)
  {
    LibXR::Mutex::LockGuard lock(event_mutex_);
    if (event == LiftEvent::SET_MODE_RELAX)
    {
      pending_events_ = {.mode_requested = true, .mode = Mode::RELAX};
      return true;
    }
    if (pending_events_.mode_requested && pending_events_.mode == Mode::RELAX)
    {
      return false;
    }
    // Let the bridge retry a busy slot. Events on different axes can share a tick.
    if (require_free &&
        (((event == LiftEvent::SET_MODE_AUTOBALANCE ||
           event == LiftEvent::SET_MODE_FRONT_ONLY) && pending_events_.mode_requested) ||
         ((event == LiftEvent::FRONT_DEPLOY || event == LiftEvent::FRONT_RETRACT) &&
          pending_events_.front != Preset::NONE) ||
         ((event == LiftEvent::REAR_DEPLOY || event == LiftEvent::REAR_RETRACT) &&
          pending_events_.back != Preset::NONE)))
    {
      return false;
    }

    switch (event)
    {
      case LiftEvent::START_CLIMB:
        if (!ClimbEnabled() || climb_.Active() || pending_events_.start_climb ||
            pending_events_.mode_requested || pending_events_.front != Preset::NONE ||
            pending_events_.back != Preset::NONE)
          return false;
        pending_events_.start_climb = true;
        break;
      case LiftEvent::SET_MODE_AUTOBALANCE:
      case LiftEvent::SET_MODE_FRONT_ONLY:
        pending_events_.mode_requested = true;
        pending_events_.mode = event == LiftEvent::SET_MODE_FRONT_ONLY
                                   ? Mode::FRONT_ONLY
                                   : Mode::AUTOBALANCE;
        break;
      case LiftEvent::FRONT_DEPLOY:
        pending_events_.front = Preset::DEPLOY;
        break;
      case LiftEvent::FRONT_RETRACT:
        pending_events_.front = Preset::RETRACT;
        break;
      case LiftEvent::REAR_DEPLOY:
        pending_events_.back = Preset::DEPLOY;
        break;
      case LiftEvent::REAR_RETRACT:
        pending_events_.back = Preset::RETRACT;
        break;
      default:
        return false;
    }
    return true;
  }

  // 持有事件锁，只在 Lift 线程执行 / Called under the event lock in the Lift thread.
  void ProcessClimb(PendingEvents& events)
  {
    if (events.mode_requested || events.front != Preset::NONE ||
        events.back != Preset::NONE)
    {
      if (climb_.Active() && !events.mode_requested)
      {
        events.mode_requested = true;
        events.mode = Mode::AUTOBALANCE;
      }
      climb_.Cancel();
      return;
    }
    if (!climb_.Active() && !events.start_climb) return;
    const float tol = param_.climb.angle_tolerance;
    const bool ready =
        current_mode_ == Mode::AUTOBALANCE && front_right_motor_ &&
        back_angle_initialized_ && std::isfinite(back_feedback_.torque) &&
        euler_age_ <= EULER_TIMEOUT_S && std::isfinite(euler_.Pitch()) &&
        param_.back_block_speed_threshold > 0 &&
        std::abs(param_.back_deploy_omega) > param_.back_block_speed_threshold &&
        param_.back_block_torque_threshold > 0 && std::isfinite(tol) && tol > 0;
    const bool deployed =
        front_state_ == FrontState::RUNNING &&
        std::abs(abs_front_left_angle_ - param_.front_left_deploy_angle) <= tol &&
        std::abs(abs_front_right_angle_ - param_.front_right_deploy_angle) <= tol;
    using Action = LiftClimb::Action;
    switch (climb_.Step(LibXR::Timebase::GetMicroseconds(), param_.climb, drive_,
                        events.start_climb, ready, deployed))
    {
      case Action::START:
        events.mode_requested = true;
        events.mode = Mode::AUTOBALANCE;
        events.front = Preset::DEPLOY;
        break;
      case Action::RETRACT:
        events.front = events.back = Preset::RETRACT;
        break;
      case Action::TAKEOVER:
        events.mode_requested = true;
        events.mode = Mode::AUTOBALANCE;
        break;
      case Action::ABORT:
        // 未确认上台时停止推进和收腿，避免主动重新伸腿。
        // Hold a retracting screw on abort. Feedback loss still goes through ControlBack.
        if (back_action_ == BackAction::RETRACT && back_angle_initialized_ &&
            !back_blocked_)
          SetBackHold(true);
        break;
      case Action::NONE:
        break;
    }
  }

  /// 在控制线程分发模式与预设请求 / Dispatch mode and preset requests in the thread
  void ProcessEvents()
  {
    PendingEvents events;
    {
      LibXR::Mutex::LockGuard lock(event_mutex_);
      events = pending_events_;
      pending_events_ = {};
      // Discard requests through the tick that confirms recovery.
      if (CheckFrontFault())
      {
        if (ClimbEnabled()) climb_.Cancel();
        return;
      }
      if (ClimbEnabled()) ProcessClimb(events);
    }
    if (events.mode_requested)
    {
      SetMode(events.mode);
    }
    if (current_mode_ == Mode::RELAX)
    {
      return;
    }
    if (events.front != Preset::NONE)
    {
      SetFrontPreset(events.front);
    }
    if (current_mode_ == Mode::AUTOBALANCE && events.back != Preset::NONE)
    {
      // 同周期后轴端点请求优先于调平 / Rear endpoint requests override leveling here
      SetBackAction(events.back == Preset::DEPLOY ? BackAction::DEPLOY
                                                  : BackAction::RETRACT);
    }
  }

  static bool UpdateFrontAxis(Motor& motor, Motor::Feedback& feedback, float zero,
                              float retract, float deploy, float& angle)
  {
    const auto RESULT = motor.Update();
    feedback = motor.GetFeedback();
    const float RAW = feedback.abs_angle;
    if (RESULT != LibXR::ErrorCode::OK || !std::isfinite(RAW) ||
        !std::isfinite(feedback.omega))
    {
      return false;
    }

    // 取最靠近行程中点的等价角，跳变点在行程外。位置环仍使用线性误差。
    // Wrap about mid-stroke, not zero or the moving target. Travel can exceed pi.
    const float CENTER = (retract + deploy) * 0.5f;
    angle = CENTER + (LibXR::CycleValue<float>(RAW - zero) - CENTER);
    return std::isfinite(angle);
  }

  // 运行中失能视为故障。清错后必须确认所有前轴失能，再等待新的拨杆事件。
  // Losing enable during motion is a fault. Require disabled feedback before rearming.
  bool CheckFrontFault()
  {
    const bool VALID = front_left_valid_ && front_right_valid_;
    if (front_state_ == FrontState::RECOVERING)
    {
      if (VALID && front_left_feedback_.state == 0 &&
          (!front_right_motor_ || front_right_feedback_.state == 0))
      {
        front_state_ = FrontState::IDLE;
      }
      return true;
    }

    const bool FAULT = !VALID || front_left_feedback_.state > 1 ||
                       (front_right_motor_ && front_right_feedback_.state > 1);
    const bool LOST_ENABLE =
        front_state_ == FrontState::RUNNING && !front_angle_initialized_;
    const bool ENABLE_TIMEOUT =
        front_state_ == FrontState::ENABLING &&
        (last_update_time_ - enable_start_).ToMicrosecond() >= FRONT_ENABLE_TIMEOUT_US;
    if (FAULT || LOST_ENABLE || ENABLE_TIMEOUT || dt_ >= 0.05f)
    {
      SetMode(Mode::RELAX);
      front_state_ = FrontState::RECOVERING;
      return true;
    }
    if (front_state_ == FrontState::ENABLING && front_angle_initialized_)
    {
      front_state_ = FrontState::RUNNING;
    }
    return false;
  }

  /**
   * @brief 刷新反馈与周期，计算后轴本次跟踪的相对输出轴位移和角速度。
   *        Refresh feedback and the time step; unwrap the rear rotor angle and
   *        convert travel and speed to the gearbox output shaft.
   */
  void Update()
  {
    const float LAST_BACK_ANGLE = back_feedback_.abs_angle;

    auto now = LibXR::Timebase::GetMicroseconds();
    dt_ = (now - last_update_time_).ToSecondf();
    last_update_time_ = now;
    euler_age_ += dt_;

    front_left_valid_ =
        UpdateFrontAxis(*front_left_motor_, front_left_feedback_, param_.front_left_zero,
                        param_.front_left_retract_angle, param_.front_left_deploy_angle,
                        abs_front_left_angle_);
    if (front_right_motor_)
    {
      front_right_valid_ =
          UpdateFrontAxis(*front_right_motor_, front_right_feedback_,
                          param_.front_right_zero, param_.front_right_retract_angle,
                          param_.front_right_deploy_angle, abs_front_right_angle_);
    }
    front_angle_initialized_ =
        front_left_valid_ && front_left_feedback_.state == 1 &&
        (!front_right_motor_ || (front_right_valid_ && front_right_feedback_.state == 1));

    const auto BACK_UPDATE_RESULT = back_motor_->Update();
    back_feedback_ = back_motor_->GetFeedback();
    // RMMotor 解码过反馈后 state 才为 1；OK 不保证本周期收到新帧。
    // RMMotor sets state to 1 after decoding; OK does not guarantee a new frame.
    if (BACK_UPDATE_RESULT != LibXR::ErrorCode::OK || back_feedback_.state != 1 ||
        !std::isfinite(static_cast<float>(back_feedback_.abs_angle)) ||
        !std::isfinite(back_feedback_.omega))
    {
      back_angle_initialized_ = false;
      blocked_condition_duration_ = 0.0f;
      return;
    }

    if (!back_angle_initialized_)
    {
      // 首帧只建立相对位移起点；重连后重新计数，无需机械回零。
      // Seed relative travel on the first sample and after reconnecting; no homing.
      back_rotor_angle_ = 0.0f;
      back_angle_initialized_ = true;
    }
    else
    {
      // CycleValue 差值自动跨圈；相邻有效反馈间转子位移必须小于半圈。
      // CycleValue unwraps the delta; rotor travel between samples must be < pi.
      back_rotor_angle_ += back_feedback_.abs_angle - LAST_BACK_ANGLE;
    }
    back_relative_angle_ = back_rotor_angle_ / BACK_REDUCTION_RATIO;
    back_omega_ = back_feedback_.omega / BACK_REDUCTION_RATIO;
  }

  void SetMode(Mode mode)
  {
    current_mode_ = mode;
    if (mode == Mode::RELAX)
    {
      SetFrontPreset(Preset::NONE);
    }
    // 切换测试档保留前轴动作，后轴重新开始 / Keep the front preset across active modes.
    SetBackAction(mode == Mode::AUTOBALANCE ? BackAction::AUTOBALANCE : BackAction::IDLE);
  }

  void SetFrontPreset(Preset preset)
  {
    front_preset_ = preset;
    target_front_left_angle_ = target_front_right_angle_ = 0.0f;
    target_front_left_omega_ = target_front_right_omega_ = 0.0f;
    front_left_torque_ = front_right_torque_ = 0.0f;
    pid_front_left_angle_.Reset();
    pid_front_left_omega_.Reset();
    pid_front_right_angle_.Reset();
    pid_front_right_omega_.Reset();
    if (preset == Preset::NONE)
    {
      front_state_ = FrontState::IDLE;
    }
    else if (front_angle_initialized_)
    {
      front_state_ = FrontState::RUNNING;
    }
    else if (front_state_ != FrontState::ENABLING)
    {
      front_state_ = FrontState::ENABLING;
      enable_start_ = last_update_time_;
    }
  }

  void SetBackAction(BackAction action)
  {
    back_action_ = action;
    back_direction_ = Preset::NONE;
    requested_back_omega_ = 0.0f;
    target_back_omega_ = 0.0f;
    back_output_ = 0.0f;
    pid_balance_.Reset();
    SetBackHold(false);
  }

  void SetBackHold(bool hold)
  {
    back_blocked_ = hold;
    if (hold) back_hold_angle_ = back_relative_angle_;
    blocked_condition_duration_ = 0.0f;
    pid_back_angle_.Reset();
    pid_back_omega_.Reset();
  }

  /// 用本周期的运动请求判向，位置保持的修正速度不参与判定。
  /// Use the current motion request, never the position-hold correction.
  void CheckBlocked(float requested_omega)
  {
    const float SPEED_THRESHOLD = param_.back_block_speed_threshold;
    if (SPEED_THRESHOLD <= 0.0f || param_.back_block_torque_threshold <= 0.0f)
    {
      return;
    }

    Preset direction = Preset::NONE;
    if (std::abs(requested_omega) > SPEED_THRESHOLD)
    {
      direction = (requested_omega > 0.0f) == (param_.back_deploy_omega > 0.0f)
                      ? Preset::DEPLOY
                      : Preset::RETRACT;
    }

    if (back_blocked_)
    {
      // 只有调平反向才能自动解除保持，手动端点动作等待新指令。
      // Only an opposite leveling request can release a hold automatically.
      if (back_action_ != BackAction::AUTOBALANCE || direction == Preset::NONE ||
          direction == back_direction_)
      {
        return;
      }
      SetBackHold(false);
    }

    // 换向当拍的 dt 属于上一方向。Start timing after the direction change.
    if (direction != back_direction_)
    {
      back_direction_ = direction;
      blocked_condition_duration_ = 0.0f;
      return;
    }

    const bool LOW_SPEED = std::abs(back_omega_) < SPEED_THRESHOLD;
    const bool HIGH_TORQUE =
        std::abs(back_feedback_.torque) > param_.back_block_torque_threshold;
    if (direction == Preset::NONE || !LOW_SPEED || !HIGH_TORQUE)
    {
      blocked_condition_duration_ = 0.0f;
      return;
    }

    constexpr float BLOCK_CONFIRM_DURATION = 0.05f;
    blocked_condition_duration_ += dt_;
    if (blocked_condition_duration_ >= BLOCK_CONFIRM_DURATION) SetBackHold(true);
  }

  void Control()
  {
    if (current_mode_ == Mode::RELAX)
    {
      Relax();
      return;
    }

    ControlFront();
    ControlBack();
  }

  float FrontTorque(float angle, float omega, float target, float lower, float upper,
                    LibXR::PID<float>& position_pid, LibXR::PID<float>& speed_pid,
                    float& speed)
  {
    speed = 0.0f;
    if (lower > upper || !std::isfinite(lower) || !std::isfinite(upper) ||
        !std::isfinite(target))
    {
      return 0.0f;
    }
    // Equal limits retain the legacy unbounded configuration.
    if (lower < upper)
    {
      target = std::clamp(target, lower, upper);
    }
    speed = position_pid.Calculate(target, angle, dt_);
    const float TORQUE = speed_pid.Calculate(speed, omega, dt_);
    // 限位外仍可向行程内运动，但速度环不能继续向外推。
    if (lower < upper &&
        ((angle <= lower && TORQUE < 0.0f) || (angle >= upper && TORQUE > 0.0f)))
    {
      speed_pid.Reset();
      return 0.0f;
    }
    return std::isfinite(TORQUE) ? TORQUE : 0.0f;
  }

  void ControlFront()
  {
    target_front_left_omega_ = target_front_right_omega_ = 0.0f;
    front_left_torque_ = front_right_torque_ = 0.0f;
    if (front_preset_ == Preset::NONE)
    {
      RelaxFront();
      return;
    }
    if (front_state_ == FrontState::RUNNING)
    {
      const bool DEPLOY = front_preset_ == Preset::DEPLOY;
      target_front_left_angle_ =
          DEPLOY ? param_.front_left_deploy_angle : param_.front_left_retract_angle;
      front_left_torque_ = FrontTorque(
          abs_front_left_angle_, front_left_feedback_.omega, target_front_left_angle_,
          param_.front_left_min_angle, param_.front_left_max_angle, pid_front_left_angle_,
          pid_front_left_omega_, target_front_left_omega_);
      if (front_right_motor_)
      {
        target_front_right_angle_ =
            DEPLOY ? param_.front_right_deploy_angle : param_.front_right_retract_angle;
        front_right_torque_ =
            FrontTorque(abs_front_right_angle_, front_right_feedback_.omega,
                        target_front_right_angle_, param_.front_right_min_angle,
                        param_.front_right_max_angle, pid_front_right_angle_,
                        pid_front_right_omega_, target_front_right_omega_);
      }
    }
    // During enable, keep an already-enabled peer at zero torque.
    auto send = [](Motor& motor, const Motor::Feedback& feedback, float torque)
    {
      if (feedback.state == 0)
      {
        motor.Enable();
      }
      else
      {
        motor.Control({.mode = Motor::ControlMode::MODE_TORQUE, .torque = torque});
      }
    };
    send(*front_left_motor_, front_left_feedback_, front_left_torque_);
    if (front_right_motor_)
    {
      send(*front_right_motor_, front_right_feedback_, front_right_torque_);
    }
  }

  void ControlBack()
  {
    const bool STALE_PITCH =
        back_action_ == BackAction::AUTOBALANCE &&
        (euler_age_ > EULER_TIMEOUT_S || !std::isfinite(euler_.Pitch()));
    if (back_action_ != BackAction::IDLE && (!back_angle_initialized_ || STALE_PITCH))
    {
      // 重连后相对角起点已变，禁止沿用旧保持位置或自动恢复运动。
      // A new rear origin invalidates the old hold. Require a new request.
      SetMode(Mode::FRONT_ONLY);
    }
    if (back_action_ == BackAction::IDLE)
    {
      back_motor_->Relax();
      return;
    }
    if (back_action_ == BackAction::AUTOBALANCE)
    {
      requested_back_omega_ = AutoBalance();
    }
    else
    {
      requested_back_omega_ = back_action_ == BackAction::DEPLOY
                                  ? param_.back_deploy_omega
                                  : -param_.back_deploy_omega;
    }

    CheckBlocked(requested_back_omega_);
    if (back_blocked_)
    {
      pid_balance_.SetIntegralError(0.0f);
      target_back_omega_ =
          pid_back_angle_.Calculate(back_hold_angle_, back_relative_angle_, dt_);
    }
    else
    {
      target_back_omega_ = requested_back_omega_;
    }
    back_output_ = pid_back_omega_.Calculate(target_back_omega_, back_omega_, dt_);
    back_motor_->Control(
        {.mode = Motor::ControlMode::MODE_CURRENT, .velocity = back_output_});
  }

  float AutoBalance()
  {
    float pitch = euler_.Pitch();
    if (std::abs(pitch) <= BALANCE_PITCH_DEADBAND_RAD)
    {
      pitch = 0.0f;
    }
    else
    {
      // 线性死区：越过死区后按超出量调平，避免边界处输出跳变。
      // Linear deadband: level by the amount beyond the band to avoid a step.
      pitch -= std::copysign(BALANCE_PITCH_DEADBAND_RAD, pitch);
    }
    const float SPEED_LIMIT = std::abs(param_.back_deploy_omega);
    const float OMEGA =
        std::clamp(pid_balance_.Calculate(0.0f, pitch, dt_), -SPEED_LIMIT, SPEED_LIMIT);
    return param_.reverse_flag ? OMEGA : -OMEGA;
  }

  void RelaxFront()
  {
    // Periodically retry ClearError for any DM fault state (>1) while recovering.
    const bool CLEAR_DUE =
        front_state_ == FrontState::RECOVERING &&
        (!clear_sent_ || (last_update_time_ - last_clear_time_).ToMicrosecond() >=
                             FRONT_CLEAR_INTERVAL_US);
    auto stop = [&](Motor& motor, const Motor::Feedback& feedback, bool valid)
    {
      if (CLEAR_DUE && valid && feedback.state > 1)
      {
        motor.ClearError();
        last_clear_time_ = last_update_time_;
        clear_sent_ = true;
      }
      else
      {
        motor.Relax();
      }
    };
    stop(*front_left_motor_, front_left_feedback_, front_left_valid_);
    if (front_right_motor_)
    {
      stop(*front_right_motor_, front_right_feedback_, front_right_valid_);
    }
  }

  void Relax()
  {
    RelaxFront();
    back_motor_->Relax();
  }

  static constexpr float EULER_TIMEOUT_S = 0.05f;
  static constexpr uint32_t FRONT_ENABLE_TIMEOUT_US = 50000U;
  static constexpr uint32_t FRONT_CLEAR_INTERVAL_US = 100000U;
  static constexpr float BACK_REDUCTION_RATIO = 3591.0f / 187.0f;  ///< M3508 P19
  static constexpr float BALANCE_PITCH_DEADBAND_RAD =
      1.0f * 3.14159265358979323846f / 180.0f;  ///< 调平 pitch 死区约 1°

  const Param param_;
  Motor* front_left_motor_;
  Motor* front_right_motor_;
  Motor* back_motor_;

  LibXR::PID<float> pid_front_left_angle_;
  LibXR::PID<float> pid_front_left_omega_;
  LibXR::PID<float> pid_front_right_angle_;
  LibXR::PID<float> pid_front_right_omega_;
  LibXR::PID<float> pid_back_angle_;
  LibXR::PID<float> pid_back_omega_;
  LibXR::PID<float> pid_balance_;

  Motor::Feedback front_left_feedback_{};
  Motor::Feedback front_right_feedback_{};
  Motor::Feedback back_feedback_{};
  LibXR::EulerAngle<float> euler_{};
  float euler_age_ = EULER_TIMEOUT_S;
  Eigen::Matrix<float, 3, 1> gyro_data_ = Eigen::Matrix<float, 3, 1>::Zero();
  float back_hold_angle_ = 0.0f;  ///< 受阻时锁存的后轴相对角度
  float target_front_left_angle_ = 0.0f;
  float target_front_right_angle_ = 0.0f;
  float target_front_left_omega_ = 0.0f;
  float target_front_right_omega_ = 0.0f;
  float front_left_torque_ = 0.0f;   ///< 左前速度环力矩输出，N·m
  float front_right_torque_ = 0.0f;  ///< 右前速度环力矩输出，N·m
  float back_output_ = 0.0f;         ///< 后轴输出
  float requested_back_omega_ = 0.0f;  ///< 调平或端点请求 / Requested rear speed
  float target_back_omega_ = 0.0f;     ///< 速度环实际目标 / Applied rear speed target
  // 以预设中点为中心的单圈相对角，可略小于零 / Single-turn angles about mid-stroke.
  float abs_front_left_angle_ = 0.0f;
  float abs_front_right_angle_ = 0.0f;
  bool front_left_valid_ = false;
  bool front_right_valid_ = true;  ///< No right motor in the single-axis configuration.
  bool front_angle_initialized_ =
      false;  ///< All configured front axes valid and enabled.
  FrontState front_state_ = FrontState::IDLE;
  LibXR::MicrosecondTimestamp enable_start_ = 0;
  LibXR::MicrosecondTimestamp last_clear_time_ = 0;
  bool clear_sent_ = false;
  // 后轴仅保留本次跟踪的相对位移，不作为调平或端点动作的位置门槛。
  // Rear travel is local to this tracking session, not a leveling or endpoint gate.
  float back_relative_angle_ = 0.0f;
  float back_omega_ = 0.0f;        ///< 后轴输出轴角速度，rad/s / Rear output speed, rad/s
  float back_rotor_angle_ = 0.0f;  ///< 后轴累计转子位移 / Accumulated rear rotor travel
  bool back_angle_initialized_ = false;  ///< 已建立累计起点 / Relative tracking seeded

  float dt_ = 0.0f;
  LibXR::MicrosecondTimestamp last_update_time_ = 0;

  Mode current_mode_ = Mode::RELAX;
  Preset front_preset_ = Preset::NONE;
  BackAction back_action_ = BackAction::IDLE;
  Preset back_direction_ = Preset::NONE;  ///< 正在检测或已锁存的方向 / Tracked direction
  bool back_blocked_ = false;  ///< 后轴受阻位置保持 / Rear blocked-position hold
  float blocked_condition_duration_ =
      0.0f;  ///< 受阻条件持续时间累加器 / Blocked condition duration accumulator
  PendingEvents pending_events_{};
  LiftClimb climb_{};
  LiftClimb::Drive drive_{};
  LibXR::Mutex event_mutex_;
  LibXR::Event lift_event_;
  LibXR::Thread thread_;
};
