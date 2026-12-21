#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <limits>
#include <memory>
#include <optional>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "goal_approach_controller/approach_speed.hpp"
#include "goal_approach_controller/goal_occupancy.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/bool.hpp"

namespace goal_approach_controller
{

// Port of the COD navigation controller wrapper. Keep the inner controller's
// direction and collision-checked path throughout the terminal approach.
// It also performs proactive shortest-path escape when the robot gets deep
// into a costmap inflation zone, before MPPI can fail on inscribed cells.
class GoalApproachController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    auto node = parent.lock();
    if (!node) {
      throw nav2_core::PlannerException("GoalApproachController parent expired");
    }
    tf_ = tf;
    node_ = parent;
    costmap_ = costmap;

    const std::string default_plugin = "nav2_mppi_controller::MPPIController";
    std::string inner_plugin;
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".inner_plugin", rclcpp::ParameterValue(default_plugin));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_distance", rclcpp::ParameterValue(1.5));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_velocity", rclcpp::ParameterValue(0.2));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_transition_distance", rclcpp::ParameterValue(0.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".proactive_escape_cost", rclcpp::ParameterValue(200.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".proactive_escape_speed", rclcpp::ParameterValue(0.4));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".proactive_escape_free_threshold", rclcpp::ParameterValue(10.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".proactive_escape_cost_weight", rclcpp::ParameterValue(2.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".proactive_escape_lookahead", rclcpp::ParameterValue(0.15));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".proactive_escape_goal_tolerance", rclcpp::ParameterValue(0.05));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".proactive_escape_max_radius", rclcpp::ParameterValue(1.5));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_occupied_cost", rclcpp::ParameterValue(250.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".global_costmap_topic",
      rclcpp::ParameterValue("global_costmap/costmap_raw"));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_blocked_topic", rclcpp::ParameterValue("/goal_blocked"));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_blocked_enter_samples", rclcpp::ParameterValue(4));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_blocked_exit_samples", rclcpp::ParameterValue(8));
    node->get_parameter(name + ".inner_plugin", inner_plugin);
    node->get_parameter(name + ".approach_distance", approach_distance_);
    node->get_parameter(name + ".approach_velocity", approach_velocity_);
    node->get_parameter(name + ".approach_transition_distance", approach_transition_distance_);
    node->get_parameter(name + ".proactive_escape_cost", escape_trigger_cost_);
    node->get_parameter(name + ".proactive_escape_speed", escape_speed_);
    node->get_parameter(name + ".proactive_escape_free_threshold", escape_free_threshold_);
    node->get_parameter(name + ".proactive_escape_cost_weight", escape_cost_weight_);
    node->get_parameter(name + ".proactive_escape_lookahead", escape_lookahead_);
    node->get_parameter(name + ".proactive_escape_goal_tolerance", escape_goal_tolerance_);
    node->get_parameter(name + ".proactive_escape_max_radius", escape_max_radius_);
    node->get_parameter(name + ".goal_occupied_cost", goal_occupied_cost_);
    node->get_parameter(name + ".global_costmap_topic", global_costmap_topic_);
    node->get_parameter(name + ".goal_blocked_topic", goal_blocked_topic_);
    node->get_parameter(name + ".goal_blocked_enter_samples", goal_blocked_enter_samples_);
    node->get_parameter(name + ".goal_blocked_exit_samples", goal_blocked_exit_samples_);
    if (!std::isfinite(approach_distance_) || approach_distance_ < 0.0 ||
      !std::isfinite(approach_velocity_) || approach_velocity_ <= 0.0 ||
      !std::isfinite(approach_transition_distance_) || approach_transition_distance_ < 0.0 ||
      approach_transition_distance_ > approach_distance_ ||
      !std::isfinite(escape_trigger_cost_) || escape_trigger_cost_ < 0.0 ||
      !std::isfinite(escape_speed_) || escape_speed_ <= 0.0 ||
      !std::isfinite(escape_free_threshold_) || escape_free_threshold_ < 0.0 ||
      (escape_trigger_cost_ > 0.0 && escape_free_threshold_ >= escape_trigger_cost_) ||
      !std::isfinite(escape_cost_weight_) || escape_cost_weight_ < 0.0 ||
      !std::isfinite(escape_lookahead_) || escape_lookahead_ <= 0.0 ||
      !std::isfinite(escape_goal_tolerance_) || escape_goal_tolerance_ <= 0.0 ||
      !std::isfinite(escape_max_radius_) || escape_max_radius_ <= 0.0 ||
      !std::isfinite(goal_occupied_cost_) || goal_occupied_cost_ < 0.0 ||
      global_costmap_topic_.empty() || goal_blocked_topic_.empty() ||
      goal_blocked_enter_samples_ <= 0 || goal_blocked_exit_samples_ <= 0 ||
      inner_plugin == "goal_approach_controller::GoalApproachController")
    {
      throw nav2_core::PlannerException("Invalid GoalApproachController configuration");
    }

    loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core", "nav2_core::Controller");
    inner_ = loader_->createUniqueInstance(inner_plugin);
    inner_->configure(parent, name, tf, costmap);
    escape_pub_ = node->create_publisher<std_msgs::msg::Bool>(
      "/inflation_escape_active", 10);
    goal_blocked_pub_ = node->create_publisher<std_msgs::msg::Bool>(
      goal_blocked_topic_, 10);
    global_costmap_sub_ = node->create_subscription<nav2_msgs::msg::Costmap>(
      global_costmap_topic_, rclcpp::QoS(10),
      [this](nav2_msgs::msg::Costmap::ConstSharedPtr msg) {
        if (!msg) {
          return;
        }
        const auto & meta = msg->metadata;
        if (!(meta.resolution > 0.0f) || meta.size_x == 0 || meta.size_y == 0 ||
          msg->data.size() != static_cast<size_t>(meta.size_x) * meta.size_y)
        {
          return;
        }
        std::lock_guard<std::mutex> lock(global_costmap_mutex_);
        global_costmap_ = msg;
      });
    RCLCPP_INFO(
      node->get_logger(),
      "GoalApproachController wrapping %s; approach %.2f m/s within %.2f m "
      "(transition %.2f m); proactive escape cost %.0f speed %.2f",
      inner_plugin.c_str(), approach_velocity_, approach_distance_,
      approach_transition_distance_, escape_trigger_cost_, escape_speed_);
  }

  void cleanup() override
  {
    publishGoalBlocked(false);
    publishEscapeState(false);
    escape_active_ = false;
    waiting_for_goal_clear_.store(false);
    goal_blocked_logged_ = false;
    costmap_blocked_latched_ = false;
    blocked_streak_ = 0;
    clear_streak_ = 0;
    global_costmap_sub_.reset();
    {
      std::lock_guard<std::mutex> lock(global_costmap_mutex_);
      global_costmap_.reset();
    }
    goal_blocked_pub_.reset();
    escape_pub_.reset();
    node_.reset();
    costmap_.reset();
    inner_->cleanup();
    inner_.reset();
    loader_.reset();
    tf_.reset();
    goal_.reset();
  }

  void activate() override {inner_->activate();}

  void deactivate() override
  {
    publishGoalBlocked(false);
    publishEscapeState(false);
    escape_active_ = false;
    waiting_for_goal_clear_.store(false);
    goal_blocked_logged_ = false;
    costmap_blocked_latched_ = false;
    blocked_streak_ = 0;
    clear_streak_ = 0;
    inner_->deactivate();
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    goal_.reset();
    if (!path.poses.empty()) {
      goal_ = path.poses.back();
      if (goal_->header.frame_id.empty()) {
        goal_->header.frame_id = path.header.frame_id;
      }
    }
    waiting_for_goal_clear_.store(isWaitingPath(path));
    inner_->setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    auto node = node_.lock();
    const bool waiting_path = waiting_for_goal_clear_.load();
    const bool raw_costmap_blocked = goal_ &&
      (isGoalOccupiedByGlobalCostmap(*goal_) ||
       isGoalOccupiedByLocalCostmap(*goal_));
    // Hysteresis: require several consecutive samples to enter/leave the
    // goal-blocked state. Local costmaps near the goal can flicker at 10 Hz,
    // which otherwise makes the controller alternate zero and moving commands.
    if (!costmap_blocked_latched_) {
      if (raw_costmap_blocked) {
        blocked_streak_ = std::min(blocked_streak_ + 1, goal_blocked_enter_samples_);
        if (blocked_streak_ >= goal_blocked_enter_samples_) {
          costmap_blocked_latched_ = true;
          clear_streak_ = 0;
        }
      } else {
        blocked_streak_ = 0;
      }
    } else {
      if (!raw_costmap_blocked) {
        clear_streak_ = std::min(clear_streak_ + 1, goal_blocked_exit_samples_);
        if (clear_streak_ >= goal_blocked_exit_samples_) {
          costmap_blocked_latched_ = false;
          blocked_streak_ = 0;
        }
      } else {
        clear_streak_ = 0;
      }
    }
    const bool blocked_now = waiting_path || costmap_blocked_latched_;
    if (blocked_now) {
      if (!goal_blocked_logged_) {
        if (node) {
          if (goal_) {
            RCLCPP_WARN(
              node->get_logger(),
              "Goal (%.2f, %.2f) is occupied; holding position until the goal is clear",
              goal_->pose.position.x, goal_->pose.position.y);
          } else {
            RCLCPP_WARN(
              node->get_logger(),
              "Goal is occupied; holding position until the goal is clear");
          }
        }
        goal_blocked_logged_ = true;
      }
      escape_active_ = false;
      publishEscapeState(false);
      publishGoalBlocked(true);
      geometry_msgs::msg::TwistStamped wait_cmd;
      wait_cmd.header = pose.header;
      if (node) {
        wait_cmd.header.stamp = node->get_clock()->now();
      }
      if (costmap_) {
        wait_cmd.header.frame_id = costmap_->getBaseFrameID();
      }
      return wait_cmd;
    }
    if (goal_blocked_logged_) {
      if (node) {
        RCLCPP_INFO(node->get_logger(), "Goal is clear; resuming navigation");
      }
      goal_blocked_logged_ = false;
    }
    publishGoalBlocked(false);
    if (node && costmap_ && escape_trigger_cost_ > 0.0) {
      geometry_msgs::msg::TwistStamped escape_cmd;
      bool escaping = false;
      auto * costmap = costmap_->getCostmap();
      if (costmap) {
        std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap->getMutex());
        unsigned int mx = 0;
        unsigned int my = 0;
        const auto & pos = pose.pose.position;
        if (std::isfinite(pos.x) && std::isfinite(pos.y) &&
          costmap->worldToMap(pos.x, pos.y, mx, my))
        {
          const double cost = static_cast<double>(costmap->getCost(mx, my));
          if (!escape_active_ && cost >= escape_trigger_cost_) {
            escape_active_ = true;
            RCLCPP_WARN(
              node->get_logger(),
              "Proactive inflation escape: cell cost %.0f at (%.2f, %.2f)",
              cost, pos.x, pos.y);
          } else if (escape_active_ && cost <= escape_free_threshold_) {
            escape_active_ = false;
            RCLCPP_INFO(
              node->get_logger(),
              "Proactive inflation escape complete at (%.2f, %.2f), cost %.0f",
              pos.x, pos.y, cost);
          }
          if (escape_active_) {
            escape_cmd.header = pose.header;
            escape_cmd.header.stamp = node->get_clock()->now();
            escape_cmd.header.frame_id = costmap_->getBaseFrameID();
            std::vector<geometry_msgs::msg::Point> path;
            if (computeInflationEscapePath(*costmap, pose, path) &&
              makeEscapeCommand(*costmap, pose, path, escape_cmd.twist))
            {
              escaping = true;
            } else {
              // Cannot produce a collision-free escape step: hold still and
              // retry next cycle instead of feeding MPPI a known-bad state.
              escape_cmd.twist = geometry_msgs::msg::Twist();
            }
          }
        }
      }
      publishEscapeState(escape_active_);
      if (escape_active_) {
        return escape_cmd;
      }
    } else if (escape_pub_) {
      publishEscapeState(false);
    }

    auto cmd = inner_->computeVelocityCommands(pose, velocity, goal_checker);
    if (!goal_ || approach_distance_ == 0.0) {
      return cmd;
    }

    auto goal = *goal_;
    goal.header.stamp = pose.header.stamp;
    geometry_msgs::msg::PoseStamped goal_in_pose_frame;
    if (!nav2_util::transformPoseInTargetFrame(
        goal, goal_in_pose_frame, *tf_, pose.header.frame_id))
    {
      throw nav2_core::PlannerException("GoalApproachController could not transform the goal");
    }
    const double distance = std::hypot(
      goal_in_pose_frame.pose.position.x - pose.pose.position.x,
      goal_in_pose_frame.pose.position.y - pose.pose.position.y);
    if (distance < approach_distance_) {
      double transition_fraction = 0.0;
      if (approach_transition_distance_ > 0.0) {
        const double full_limit_distance = approach_distance_ - approach_transition_distance_;
        transition_fraction = std::clamp(
          (distance - full_limit_distance) / approach_transition_distance_, 0.0, 1.0);
      }
      limitApproachSpeed(cmd.twist, approach_velocity_, transition_fraction);
    }
    return cmd;
  }

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    inner_->setSpeedLimit(speed_limit, percentage);
  }

private:
  bool isGoalOccupiedByLocalCostmap(const geometry_msgs::msg::PoseStamped & goal) const
  {
    if (!costmap_ || !tf_) {
      return false;
    }
    auto * local = costmap_->getCostmap();
    if (!local) {
      return false;
    }
    geometry_msgs::msg::PoseStamped goal_in_local = goal;
    const std::string target_frame = costmap_->getGlobalFrameID();
    if (!goal_in_local.header.frame_id.empty() && !target_frame.empty() &&
      goal_in_local.header.frame_id != target_frame)
    {
      geometry_msgs::msg::PoseStamped transformed;
      try {
        if (!nav2_util::transformPoseInTargetFrame(
            goal_in_local, transformed, *tf_, target_frame))
        {
          return false;
        }
      } catch (const std::exception &) {
        return false;
      }
      goal_in_local = transformed;
    }
    const double x = goal_in_local.pose.position.x;
    const double y = goal_in_local.pose.position.y;
    if (!std::isfinite(x) || !std::isfinite(y)) {
      return false;
    }
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*local->getMutex());
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!local->worldToMap(x, y, mx, my)) {
      return false;
    }
    return isBlockedCellCost(
      static_cast<unsigned int>(local->getCost(mx, my)), goal_occupied_cost_);
  }

  bool isGoalOccupiedByGlobalCostmap(const geometry_msgs::msg::PoseStamped & goal) const
  {
    std::shared_ptr<const nav2_msgs::msg::Costmap> map;
    {
      std::lock_guard<std::mutex> lock(global_costmap_mutex_);
      map = global_costmap_;
    }
    if (!map) {
      return false;
    }
    // The global costmap and Nav2 goals share the map frame. If a caller
    // supplies another frame, skip the early costmap check and rely on the
    // marked waiting path from ExactGoalPlanner instead.
    const auto & frame = map->header.frame_id;
    if (!goal.header.frame_id.empty() && !frame.empty() &&
      goal.header.frame_id != frame)
    {
      return false;
    }
    const double x = goal.pose.position.x;
    const double y = goal.pose.position.y;
    if (!std::isfinite(x) || !std::isfinite(y)) {
      return false;
    }
    const auto & meta = map->metadata;
    const double res = static_cast<double>(meta.resolution);
    if (!(res > 0.0) || meta.size_x == 0 || meta.size_y == 0) {
      return false;
    }
    const double mx = std::floor((x - meta.origin.position.x) / res);
    const double my = std::floor((y - meta.origin.position.y) / res);
    if (mx < 0.0 || my < 0.0 ||
      mx >= static_cast<double>(meta.size_x) ||
      my >= static_cast<double>(meta.size_y))
    {
      return false;
    }
    const size_t idx = static_cast<size_t>(my) * meta.size_x +
      static_cast<size_t>(mx);
    if (idx >= map->data.size()) {
      return false;
    }
    return isBlockedCellCost(
      static_cast<unsigned int>(map->data[idx]), goal_occupied_cost_);
  }

  void publishGoalBlocked(bool blocked)
  {
    if (!goal_blocked_pub_) {
      return;
    }
    std_msgs::msg::Bool flag;
    flag.data = blocked;
    goal_blocked_pub_->publish(flag);
  }

  void publishEscapeState(bool active)
  {
    if (escape_pub_) {
      std_msgs::msg::Bool flag;
      flag.data = active;
      escape_pub_->publish(flag);
    }
  }

  bool computeInflationEscapePath(
    const nav2_costmap_2d::Costmap2D & costmap,
    const geometry_msgs::msg::PoseStamped & pose,
    std::vector<geometry_msgs::msg::Point> & path) const
  {
    path.clear();
    const int sx = static_cast<int>(costmap.getSizeInCellsX());
    const int sy = static_cast<int>(costmap.getSizeInCellsY());
    const double res = costmap.getResolution();
    if (!(res > 0.0) || sx <= 0 || sy <= 0) {
      return false;
    }
    unsigned int start_x_u = 0;
    unsigned int start_y_u = 0;
    const auto & pos = pose.pose.position;
    if (!costmap.worldToMap(pos.x, pos.y, start_x_u, start_y_u)) {
      return false;
    }
    const int start_x = static_cast<int>(start_x_u);
    const int start_y = static_cast<int>(start_y_u);
    const int start = start_x + start_y * sx;
    const unsigned int start_cost = costmap.getCost(start_x_u, start_y_u);
    if (static_cast<double>(start_cost) <= escape_free_threshold_) {
      return false;
    }
    // Never move into a deeper cost band than the current cell: exit the
    // existing inflation zone toward free space, but refuse directions that
    // push into a higher-cost obstacle region.
    const double allowed_cost = std::max(
      escape_free_threshold_, static_cast<double>(start_cost));
    auto hard_blocked = [allowed_cost](double cost) {
        return cost >= static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE) ||
               cost > allowed_cost;
      };
    const int total = sx * sy;
    const double inf = std::numeric_limits<double>::infinity();
    std::vector<double> best(static_cast<size_t>(total), inf);
    std::vector<int> prev(static_cast<size_t>(total), -1);
    using Node = std::pair<double, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
    best[start] = 0.0;
    pq.push({0.0, start});
    static const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    auto is_free = [&](unsigned int x, unsigned int y) {
        return static_cast<double>(costmap.getCost(x, y)) <= escape_free_threshold_;
      };
    auto is_robust_free = [&](int idx) {
        const int x = idx % sx;
        const int y = idx / sx;
        for (int j = -1; j <= 1; ++j) {
          for (int i = -1; i <= 1; ++i) {
            const int nx = x + i;
            const int ny = y + j;
            if (nx < 0 || ny < 0 || nx >= sx || ny >= sy) {
              return false;
            }
            if (!is_free(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny))) {
              return false;
            }
          }
        }
        return true;
      };

    int goal = -1;
    int fallback_goal = -1;
    const double max_cells = escape_max_radius_ / res;
    while (!pq.empty()) {
      const auto [cur_cost, idx] = pq.top();
      pq.pop();
      if (cur_cost > best[static_cast<size_t>(idx)] + 1e-9) {
        continue;
      }
      const int cx = idx % sx;
      const int cy = idx / sx;
      if (is_free(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy))) {
        if (fallback_goal < 0) {
          fallback_goal = idx;
        }
        if (is_robust_free(idx)) {
          goal = idx;
          break;
        }
      }
      for (int k = 0; k < 8; ++k) {
        const int nx = cx + dx[k];
        const int ny = cy + dy[k];
        if (nx < 0 || ny < 0 || nx >= sx || ny >= sy) {
          continue;
        }
        const double dist_cells = std::hypot(nx - start_x, ny - start_y);
        if (dist_cells > max_cells + 1e-6) {
          continue;
        }
        const int nidx = nx + ny * sx;
        if (hard_blocked(static_cast<double>(costmap.getCost(
            static_cast<unsigned int>(nx), static_cast<unsigned int>(ny)))))
        {
          continue;
        }
        if (k >= 4) {
          // Prevent corner cutting across blocked orthogonal cells.
          if (hard_blocked(static_cast<double>(costmap.getCost(
              static_cast<unsigned int>(nx), static_cast<unsigned int>(cy)))) ||
            hard_blocked(static_cast<double>(costmap.getCost(
              static_cast<unsigned int>(cx), static_cast<unsigned int>(ny)))))
          {
            continue;
          }
        }
        const unsigned char ncost_u = costmap.getCost(
          static_cast<unsigned int>(nx), static_cast<unsigned int>(ny));
        const double ncost = static_cast<double>(ncost_u);
        const double step = res * ((k >= 4) ? M_SQRT2 : 1.0);
        const double penalty =
          1.0 + escape_cost_weight_ *
          std::max(0.0, ncost - escape_free_threshold_) / 255.0;
        const double cand = cur_cost + step * penalty;
        if (cand < best[static_cast<size_t>(nidx)]) {
          best[static_cast<size_t>(nidx)] = cand;
          prev[static_cast<size_t>(nidx)] = idx;
          pq.push({cand, nidx});
        }
      }
    }
    if (goal < 0) {
      goal = fallback_goal;
    }
    if (goal < 0) {
      return false;
    }
    std::vector<int> cells;
    for (int cur = goal; cur >= 0; cur = prev[static_cast<size_t>(cur)]) {
      cells.push_back(cur);
      if (cur == start) {
        break;
      }
    }
    std::reverse(cells.begin(), cells.end());
    for (int idx : cells) {
      const int cx = idx % sx;
      const int cy = idx / sx;
      double wx = 0.0;
      double wy = 0.0;
      costmap.mapToWorld(
        static_cast<unsigned int>(cx), static_cast<unsigned int>(cy), wx, wy);
      geometry_msgs::msg::Point point;
      point.x = wx;
      point.y = wy;
      point.z = 0.0;
      path.push_back(point);
    }
    return path.size() >= 2;
  }

  bool makeEscapeCommand(
    const nav2_costmap_2d::Costmap2D & costmap,
    const geometry_msgs::msg::PoseStamped & pose,
    const std::vector<geometry_msgs::msg::Point> & path,
    geometry_msgs::msg::Twist & twist) const
  {
    if (path.empty()) {
      return false;
    }
    const double px = pose.pose.position.x;
    const double py = pose.pose.position.y;
    double remaining = 0.0;
    double prev_x = px;
    double prev_y = py;
    for (const auto & point : path) {
      remaining += std::hypot(point.x - prev_x, point.y - prev_y);
      prev_x = point.x;
      prev_y = point.y;
    }
    if (remaining <= escape_goal_tolerance_) {
      return false;
    }
    const double lookahead = std::min(escape_lookahead_, remaining);
    double acc = 0.0;
    double last_x = px;
    double last_y = py;
    double target_x = path.back().x;
    double target_y = path.back().y;
    for (const auto & point : path) {
      const double seg = std::hypot(point.x - last_x, point.y - last_y);
      if (seg > 1e-9 && acc + seg >= lookahead) {
        const double f = (lookahead - acc) / seg;
        target_x = last_x + f * (point.x - last_x);
        target_y = last_y + f * (point.y - last_y);
        break;
      }
      acc += seg;
      last_x = point.x;
      last_y = point.y;
    }
    double dx = target_x - px;
    double dy = target_y - py;
    const double distance = std::hypot(dx, dy);
    if (distance < 1e-3) {
      return false;
    }
    dx /= distance;
    dy /= distance;
    unsigned int start_mx = 0;
    unsigned int start_my = 0;
    if (!costmap.worldToMap(px, py, start_mx, start_my)) {
      return false;
    }
    const double allowed_cost = std::max(
      escape_free_threshold_,
      static_cast<double>(costmap.getCost(start_mx, start_my)));
    const double scan = std::min(0.30, distance);
    const double step = std::max(costmap.getResolution() * 0.5, 0.01);
    for (double s = step; s <= scan + 1e-9; s += step) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (!costmap.worldToMap(px + dx * s, py + dy * s, mx, my)) {
        return false;
      }
      const double cost = static_cast<double>(costmap.getCost(mx, my));
      if (cost >= static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE) ||
        cost > allowed_cost)
      {
        return false;
      }
    }
    const double brake = std::sqrt(std::max(0.0, 2.0 * 1.5 * (remaining - 0.03)));
    const double speed = std::min(escape_speed_, std::max(0.06, brake));
    const auto & q = pose.pose.orientation;
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    twist.linear.x = (c * dx + s * dy) * speed;
    twist.linear.y = (-s * dx + c * dy) * speed;
    twist.angular.z = 0.0;
    return true;
  }

  std::weak_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr escape_pub_;
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  pluginlib::UniquePtr<nav2_core::Controller> inner_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::optional<geometry_msgs::msg::PoseStamped> goal_;
  double approach_distance_{1.5};
  double approach_velocity_{0.2};
  double approach_transition_distance_{0.0};
  double escape_trigger_cost_{200.0};
  double escape_speed_{0.4};
  double escape_free_threshold_{10.0};
  double escape_cost_weight_{2.0};
  double escape_lookahead_{0.15};
  double escape_goal_tolerance_{0.05};
  double escape_max_radius_{1.5};
  bool escape_active_{false};
  double goal_occupied_cost_{250.0};
  std::string global_costmap_topic_;
  std::string goal_blocked_topic_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr goal_blocked_pub_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr global_costmap_sub_;
  mutable std::mutex global_costmap_mutex_;
  std::shared_ptr<const nav2_msgs::msg::Costmap> global_costmap_;
  std::atomic<bool> waiting_for_goal_clear_{false};
  bool goal_blocked_logged_{false};
  int goal_blocked_enter_samples_{4};
  int goal_blocked_exit_samples_{8};
  int blocked_streak_{0};
  int clear_streak_{0};
  bool costmap_blocked_latched_{false};
};

}  // namespace goal_approach_controller

PLUGINLIB_EXPORT_CLASS(goal_approach_controller::GoalApproachController, nav2_core::Controller)
