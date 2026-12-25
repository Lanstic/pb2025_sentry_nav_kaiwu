#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "sentry_decision/region_map.hpp"
#include "sentry_decision/waypoints.hpp"

namespace sentry_decision
{

class DecisionContext
{
public:
  RegionMap regions;
  std::vector<Waypoint> waypoints;
  double default_wait_s{2.0};
  bool require_referee{true};

  // Spin control (gain-region high-spin feature)
  std::string spin_region{"gain_region"};
  uint8_t spin_normal_mode{2};
  uint8_t spin_high_mode{4};
  double spin_down_threshold_rad_s{3.4};
  double spin_down_hold_s{0.25};
  double spin_feedback_timeout_s{0.6};
  double spin_region_wait_sec{5.0};

  void setReferee(float hp, bool zone_status, bool is_defence, bool is_attack)
  {
    std::lock_guard<std::mutex> lock(referee_mutex_);
    hp_ = hp;
    zone_status_ = zone_status;
    is_defence_ = is_defence;
    is_attack_ = is_attack;
    last_referee_ = std::chrono::steady_clock::now();
    has_referee_ = true;
  }

  bool refereeStale(double timeout_s) const
  {
    if (!require_referee) {
      return false;
    }
    std::lock_guard<std::mutex> lock(referee_mutex_);
    if (!has_referee_) {
      return true;
    }
    const auto age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_referee_);
    return age.count() > timeout_s;
  }

  bool hpBelow(double threshold) const
  {
    std::lock_guard<std::mutex> lock(referee_mutex_);
    return has_referee_ && hp_ < threshold;
  }

  bool hpAtLeast(double threshold) const
  {
    std::lock_guard<std::mutex> lock(referee_mutex_);
    return has_referee_ && hp_ >= threshold;
  }

  bool zoneMissing() const
  {
    std::lock_guard<std::mutex> lock(referee_mutex_);
    return has_referee_ && !zone_status_;
  }

  bool zoneCaptured() const
  {
    std::lock_guard<std::mutex> lock(referee_mutex_);
    return has_referee_ && zone_status_;
  }

  bool defenceActive() const
  {
    std::lock_guard<std::mutex> lock(referee_mutex_);
    return has_referee_ && is_defence_;
  }

  bool defenceEnded() const
  {
    std::lock_guard<std::mutex> lock(referee_mutex_);
    return has_referee_ && !is_defence_;
  }

  void setGoalBlocked(bool blocked)
  {
    goal_blocked_.store(blocked);
  }

  bool goalBlocked() const
  {
    return goal_blocked_.load();
  }

  void setSpinModeRequest(uint8_t mode)
  {
    spin_mode_request_.store(mode);
  }

  uint8_t spinModeRequest() const
  {
    return spin_mode_request_.load();
  }

  void setSpinObservation(double rate)
  {
    std::lock_guard<std::mutex> lock(spin_feedback_mutex_);
    spin_rate_ = rate;
    spin_rate_stamp_ = std::chrono::steady_clock::now();
    has_spin_rate_ = true;
  }

  void setSerialMotionWz(double rate)
  {
    std::lock_guard<std::mutex> lock(spin_feedback_mutex_);
    motion_wz_ = rate;
    motion_wz_stamp_ = std::chrono::steady_clock::now();
    has_motion_wz_ = true;
  }

  bool spinFeedback(double & rate) const
  {
    std::lock_guard<std::mutex> lock(spin_feedback_mutex_);
    const auto now = std::chrono::steady_clock::now();
    const auto timeout = std::chrono::duration<double>(spin_feedback_timeout_s);
    if (has_spin_rate_ && (now - spin_rate_stamp_) <= timeout) {
      rate = spin_rate_;
      return true;
    }
    if (has_motion_wz_ && (now - motion_wz_stamp_) <= timeout) {
      rate = motion_wz_;
      return true;
    }
    return false;
  }

  void setDecisionState(const std::string & state)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    decision_state_ = state;
  }

  std::string decisionState() const
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return decision_state_;
  }

  void setAutoaimEnable(bool enabled)
  {
    autoaim_enable_.store(enabled);
  }

  bool autoaimEnabled() const
  {
    return autoaim_enable_.load();
  }

  void setAutoaimEngaged(bool engaged)
  {
    std::lock_guard<std::mutex> lock(autoaim_mutex_);
    autoaim_engaged_ = engaged;
    autoaim_engaged_stamp_ = std::chrono::steady_clock::now();
    has_autoaim_engaged_ = true;
  }

  bool autoaimEngagedFresh(double timeout_s) const
  {
    std::lock_guard<std::mutex> lock(autoaim_mutex_);
    if (!has_autoaim_engaged_ || !autoaim_engaged_) {
      return false;
    }
    const auto age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - autoaim_engaged_stamp_);
    return age.count() <= timeout_s;
  }

  double autoaim_engaged_timeout_s{0.6};

private:
  mutable std::mutex referee_mutex_;
  bool has_referee_{false};
  float hp_{0.0F};
  bool zone_status_{false};
  bool is_defence_{false};
  bool is_attack_{false};
  std::chrono::steady_clock::time_point last_referee_{};

  std::atomic<bool> goal_blocked_{false};
  std::atomic<uint8_t> spin_mode_request_{2};
  std::atomic<bool> autoaim_enable_{false};

  mutable std::mutex autoaim_mutex_;
  bool autoaim_engaged_{false};
  std::chrono::steady_clock::time_point autoaim_engaged_stamp_{};
  bool has_autoaim_engaged_{false};

  mutable std::mutex spin_feedback_mutex_;
  bool has_spin_rate_{false};
  double spin_rate_{0.0};
  std::chrono::steady_clock::time_point spin_rate_stamp_{};
  bool has_motion_wz_{false};
  double motion_wz_{0.0};
  std::chrono::steady_clock::time_point motion_wz_stamp_{};

  mutable std::mutex state_mutex_;
  std::string decision_state_{"IDLE"};
};

}  // namespace sentry_decision
