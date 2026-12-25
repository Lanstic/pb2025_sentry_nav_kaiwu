#pragma once

#include <atomic>
#include <chrono>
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

private:
  mutable std::mutex referee_mutex_;
  bool has_referee_{false};
  float hp_{0.0F};
  bool zone_status_{false};
  bool is_defence_{false};
  bool is_attack_{false};
  std::chrono::steady_clock::time_point last_referee_{};

  std::atomic<bool> goal_blocked_{false};

  mutable std::mutex state_mutex_;
  std::string decision_state_{"IDLE"};
};

}  // namespace sentry_decision
