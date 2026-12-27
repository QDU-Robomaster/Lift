#pragma once

#include <cmath>
#include <cstdint>

// 时序只在 Lift 线程推进 / Only the lift thread advances the sequence.
class LiftClimb
{
 public:
  struct Param
  {
    bool enabled = false;
    float speed = 0.3f;             // 车头方向 m/s / Forward speed
    float torque_rise = 0.03f;      // 单侧后驱动电机增量 N·m，待实测 / Provisional
    float angle_tolerance = 0.08f;  // 前爪到位误差 rad / Deployment tolerance
    float y_deadband = 0.1f;        // 归一化操作手输入 / Normalized operator input
    uint32_t timeout_ms = 8000;     // 整次自动推进上限 / Overall drive deadline
  };

  struct Drive
  {
    uint64_t feedback_time;
    uint64_t cmd_time;
    float y;
    float left;  // 两侧均以车辆前进为正 / Positive in the forward direction
    float right;
    bool valid;
  };

  enum class Phase : uint8_t
  {
    IDLE,
    DEPLOY,
    ADVANCE,
    RETRACT
  };
  enum class Action : uint8_t
  {
    NONE,
    START,
    RETRACT,
    TAKEOVER,
    ABORT
  };

  bool Active() const { return phase_ != Phase::IDLE; }
  void Cancel()
  {
    phase_ = Phase::IDLE;
    y_direction_ = 0;
    y_since_ = 0;
    ResetContact();
  }

  // 只在状态切换时发动作，避免重复复位 PID 和后腿受阻滤波。
  // Issue each preset once so PID state and the screw stall timer survive.
  Action Step(uint64_t now, const Param& p, const Drive& drive, bool start, bool ready,
              bool deployed)
  {
    const bool gap = now - lift_time_ > FRESH_US ||
                     drive.cmd_time - last_cmd_ > FRESH_US ||
                     drive.feedback_time - last_feedback_ > FRESH_US;
    lift_time_ = now;
    last_cmd_ = drive.cmd_time;
    last_feedback_ = drive.feedback_time;
    const bool healthy = ready && drive.valid && drive.cmd_time && drive.feedback_time &&
                         now - drive.feedback_time <= FRESH_US &&
                         now - drive.cmd_time <= FRESH_US && std::isfinite(drive.y) &&
                         std::isfinite(drive.left) && std::isfinite(drive.right);
    if (!Active())
    {
      if (!start || !healthy || !p.enabled || !(p.speed > 0 && std::isfinite(p.speed)) ||
          !(p.torque_rise > 0 && std::isfinite(p.torque_rise)) ||
          !(p.y_deadband >= 0 && p.y_deadband < 1) || p.timeout_ms == 0 ||
          std::abs(drive.y) > p.y_deadband)
        return Action::NONE;
      started_ = now;
      phase_ = Phase::DEPLOY;
      return Action::START;
    }
    if (gap || !healthy || Expired(now, p))
    {
      Cancel();
      return Action::ABORT;
    }
    // 按操作者指令时间戳计时，回中和换向重新计时 / Ignore repeated samples.
    const int direction = (drive.y > p.y_deadband) - (drive.y < -p.y_deadband);
    if (direction != y_direction_)
    {
      y_direction_ = direction;
      y_since_ = drive.cmd_time;
    }
    if (direction != 0 && drive.cmd_time - y_since_ >= TAKEOVER_US)
    {
      Cancel();
      return Action::TAKEOVER;
    }
    if (phase_ == Phase::RETRACT) return Action::NONE;
    if (!deployed)
    {
      if (phase_ == Phase::ADVANCE) ResetContact();
      phase_ = Phase::DEPLOY;
      return Action::NONE;
    }
    phase_ = Phase::ADVANCE;
    if (drive.feedback_time == last_sample_) return Action::NONE;
    last_sample_ = drive.feedback_time;
    if (!UpdateTorque(drive) || left_filtered_ <= 0 || right_filtered_ <= 0 ||
        left_filtered_ - left_base_ < p.torque_rise ||
        right_filtered_ - right_base_ < p.torque_rise)
      contact_since_ = 0;
    else if (!contact_since_)
      contact_since_ = drive.feedback_time;
    else if (drive.feedback_time - contact_since_ >= CONTACT_US)
    {
      phase_ = Phase::RETRACT;
      return Action::RETRACT;
    }
    return Action::NONE;
  }

 private:
  static constexpr uint64_t FRESH_US = 30000;
  static constexpr uint64_t TAKEOVER_US = 100000;
  static constexpr uint64_t BASELINE_US = 100000;
  static constexpr uint64_t CONTACT_US = 30000;
  bool Expired(uint64_t now, const Param& p) const
  {
    return now - started_ >= uint64_t{p.timeout_ms} * 1000;
  }

  Phase phase_ = Phase::IDLE;
  uint64_t last_cmd_ = 0, last_feedback_ = 0;
  uint64_t lift_time_ = 0, started_ = 0, y_since_ = 0;
  uint64_t last_sample_ = 0, contact_since_ = 0;
  int y_direction_ = 0;

  // 500 Hz 时，100 ms 延迟加两个窗口中较早的 10 帧，共需 60 帧。
  // Buffer the lag plus one filter window, allowing for sampling jitter.
  static constexpr unsigned HISTORY_SIZE = 64;
  static constexpr unsigned FILTER_SAMPLES = 10;
  struct Sample
  {
    uint64_t time;
    float left, right;
  };
  Sample history_[HISTORY_SIZE]{};
  unsigned next_ = 0, count_ = 0;
  float left_base_ = 0, right_base_ = 0;
  float left_filtered_ = 0, right_filtered_ = 0;

  void ResetContact()
  {
    next_ = count_ = 0;
    last_sample_ = contact_since_ = 0;
    left_base_ = right_base_ = left_filtered_ = right_filtered_ = 0;
  }

  const Sample& Ago(unsigned lag) const
  {
    return history_[(next_ + HISTORY_SIZE - 1 - lag) % HISTORY_SIZE];
  }

  void Mean(unsigned lag, float& left, float& right) const
  {
    left = right = 0;
    for (unsigned i = 0; i < FILTER_SAMPLES; ++i)
    {
      const auto& sample = Ago(lag + i);
      left += sample.left;
      right += sample.right;
    }
    left /= FILTER_SAMPLES;
    right /= FILTER_SAMPLES;
  }

  bool UpdateTorque(const Drive& drive)
  {
    history_[next_] = {drive.feedback_time, drive.left, drive.right};
    next_ = (next_ + 1) % HISTORY_SIZE;
    if (count_ < HISTORY_SIZE) ++count_;
    if (count_ < FILTER_SAMPLES) return false;
    Mean(0, left_filtered_, right_filtered_);

    // 按反馈时间寻找 100 ms 前的最近一帧，不按线程调用次数计时。
    // Compare matching trailing means using the feedback clock.
    unsigned lag = 0;
    while (lag < count_ && drive.feedback_time - Ago(lag).time < BASELINE_US) ++lag;
    if (lag + FILTER_SAMPLES > count_) return false;
    Mean(lag, left_base_, right_base_);
    return true;
  }
};
