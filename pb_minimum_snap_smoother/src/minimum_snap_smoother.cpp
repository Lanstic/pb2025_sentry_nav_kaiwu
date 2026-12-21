#include "pb_minimum_snap_smoother/minimum_snap_smoother.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <vector>

#include <Eigen/Dense>

#include "minimumSnap.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pb_minimum_snap_smoother
{
namespace
{
double now_s()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

double point_segment_distance(
  const Eigen::Vector2f & p, const Eigen::Vector2f & a, const Eigen::Vector2f & b)
{
  const Eigen::Vector2f ab = b - a;
  const float len2 = ab.squaredNorm();
  if (len2 <= 1e-12f) {
    return (p - a).norm();
  }
  const float t = std::max(0.f, std::min(1.f, (p - a).dot(ab) / len2));
  return (p - (a + t * ab)).norm();
}

void simplify_dp(
  const std::vector<Eigen::Vector2f> & pts, size_t first, size_t last, float tolerance,
  std::vector<bool> & keep)
{
  if (last <= first + 1) {
    return;
  }
  float max_dist = -1.f;
  size_t max_idx = first;
  for (size_t i = first + 1; i < last; ++i) {
    const float d = static_cast<float>(
      point_segment_distance(pts[i], pts[first], pts[last]));
    if (d > max_dist) {
      max_dist = d;
      max_idx = i;
    }
  }
  if (max_dist > tolerance) {
    keep[max_idx] = true;
    simplify_dp(pts, first, max_idx, tolerance, keep);
    simplify_dp(pts, max_idx, last, tolerance, keep);
  }
}

std::vector<Eigen::Vector2f> reduce_path(
  const std::vector<Eigen::Vector2f> & input, float tolerance,
  float spacing, int max_points)
{
  std::vector<Eigen::Vector2f> pts;
  pts.reserve(input.size());
  for (const auto & p : input) {
    if (pts.empty() || (p - pts.back()).norm() > 1e-4f) {
      pts.push_back(p);
    }
  }
  if (pts.size() <= 2) {
    return pts;
  }
  std::vector<Eigen::Vector2f> simplified;
  float tol = std::max(tolerance, 1e-3f);
  for (int attempt = 0; attempt < 8; ++attempt) {
    std::vector<bool> keep(pts.size(), false);
    keep.front() = keep.back() = true;
    simplify_dp(pts, 0, pts.size() - 1, tol, keep);
    simplified.clear();
    for (size_t i = 0; i < pts.size(); ++i) {
      if (keep[i]) {
        simplified.push_back(pts[i]);
      }
    }
    if (static_cast<int>(simplified.size()) <= std::max(2, max_points)) {
      return simplified;
    }
    tol *= 2.f;
  }
  // Last resort: uniform subsampling along the original polyline.
  simplified.clear();
  const int n = std::max(2, max_points);
  for (int i = 0; i < n; ++i) {
    const size_t idx = static_cast<size_t>(
      std::llround(static_cast<double>(i) * (pts.size() - 1) / (n - 1)));
    simplified.push_back(pts[idx]);
  }
  return simplified;
}

void densify_long_segments(
  std::vector<Eigen::Vector2f> & pts, float spacing, int max_points)
{
  if (pts.size() < 2 || spacing <= 0.f) {
    return;
  }
  std::vector<Eigen::Vector2f> out;
  out.push_back(pts.front());
  for (size_t i = 1; i < pts.size(); ++i) {
    const Eigen::Vector2f a = pts[i - 1];
    const Eigen::Vector2f b = pts[i];
    const float len = (b - a).norm();
    const int parts = std::max(
      1, std::min(8, static_cast<int>(std::ceil(len / spacing))));
    for (int k = 1; k <= parts; ++k) {
      const float t = static_cast<float>(k) / static_cast<float>(parts);
      const Eigen::Vector2f q = a + t * (b - a);
      if (out.empty() || (q - out.back()).norm() > 1e-4f) {
        out.push_back(q);
      }
    }
  }
  if (static_cast<int>(out.size()) > max_points) {
    std::vector<Eigen::Vector2f> trimmed;
    trimmed.reserve(max_points);
    for (int i = 0; i < max_points; ++i) {
      const size_t idx = static_cast<size_t>(
        std::llround(static_cast<double>(i) * (out.size() - 1) / (max_points - 1)));
      trimmed.push_back(out[idx]);
    }
    trimmed.front() = out.front();
    trimmed.back() = out.back();
    pts.swap(trimmed);
  } else {
    pts.swap(out);
  }
}

double polyline_length(const std::vector<Eigen::Vector2f> & pts)
{
  double length = 0.0;
  for (size_t i = 1; i < pts.size(); ++i) {
    length += (pts[i] - pts[i - 1]).norm();
  }
  return length;
}
}  // namespace

void MinimumSnapSmoother::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer>,
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
  std::shared_ptr<nav2_costmap_2d::FootprintSubscriber>)
{
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error("MinimumSnapSmoother: failed to lock parent node");
  }
  name_ = name;
  costmap_sub_ = costmap_sub;

  auto get_double = [&](const std::string & key, double def) {
    const std::string full = name_ + "." + key;
    if (!node_->has_parameter(full)) {
      node_->declare_parameter(full, def);
    }
    return node_->get_parameter(full).as_double();
  };
  auto get_int = [&](const std::string & key, int def) {
    const std::string full = name_ + "." + key;
    if (!node_->has_parameter(full)) {
      node_->declare_parameter(full, def);
    }
    return static_cast<int>(node_->get_parameter(full).as_int());
  };
  auto get_bool = [&](const std::string & key, bool def) {
    const std::string full = name_ + "." + key;
    if (!node_->has_parameter(full)) {
      node_->declare_parameter(full, def);
    }
    return node_->get_parameter(full).as_bool();
  };

  obstacle_cost_threshold_ = get_double("obstacle_cost_threshold", 200.0);
  simplify_tolerance_ = get_double("simplify_tolerance", 0.05);
  control_spacing_ = get_double("control_spacing", 0.6);
  max_control_points_ = get_int("max_control_points", 30);
  max_speed_ = get_double("max_speed", 1.2);
  max_acc_ = get_double("max_acc", 4.5);
  corridor_range_ = get_double("corridor_range", 2.5);
  collision_iterations_ = get_int("collision_iterations", 4);
  time_limit_ = get_double("time_limit", 1.0);
  strict_collision_ = get_bool("strict_collision", true);
  norm_time_ = get_bool("norm_time", false);
  constrain_init_velocity_ = get_bool("constrain_init_velocity", false);

  RCLCPP_INFO(
    node_->get_logger(),
    "MinimumSnapSmoother configured: cost_threshold=%.1f tol=%.3f spacing=%.2f "
    "max_points=%d max_speed=%.2f max_acc=%.2f corridor=%.2f iters=%d",
    obstacle_cost_threshold_, simplify_tolerance_, control_spacing_,
    max_control_points_, max_speed_, max_acc_, corridor_range_, collision_iterations_);
}

bool MinimumSnapSmoother::smooth(
  nav_msgs::msg::Path & path, const rclcpp::Duration & max_time)
{
  if (path.poses.size() < 3 || !costmap_sub_) {
    return true;
  }
  auto costmap = costmap_sub_->getCostmap();
  if (!costmap) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "MinimumSnapSmoother: no costmap received; keeping original path");
    return true;
  }
  const double t0 = now_s();
  int width = static_cast<int>(costmap->getSizeInCellsX());
  int height = static_cast<int>(costmap->getSizeInCellsY());
  const float res = static_cast<float>(costmap->getResolution());
  const float ox = static_cast<float>(costmap->getOriginX());
  const float oy = static_cast<float>(costmap->getOriginY());
  if (width <= 0 || height <= 0 || res <= 0.f) {
    return true;
  }

  std::vector<unsigned char> map_data(static_cast<size_t>(width) * height);
  const unsigned char * cmap = costmap->getCharMap();
  for (size_t i = 0; i < map_data.size(); ++i) {
    map_data[i] = (static_cast<double>(cmap[i]) >= obstacle_cost_threshold_) ? 0 : 255;
  }

  std::vector<Eigen::Vector2f> world_pts;
  world_pts.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    world_pts.emplace_back(
      static_cast<float>(pose.pose.position.x),
      static_cast<float>(pose.pose.position.y));
  }
  auto reduced_world = reduce_path(
    world_pts, static_cast<float>(simplify_tolerance_),
    static_cast<float>(control_spacing_), max_control_points_);
  densify_long_segments(
    reduced_world, static_cast<float>(control_spacing_), max_control_points_);
  if (reduced_world.size() < 3) {
    return true;  // straight path: no smoothing needed
  }

  std::vector<Eigen::Vector2f> local_pts;
  local_pts.reserve(reduced_world.size());
  bool in_bounds = true;
  for (const auto & p : reduced_world) {
    const Eigen::Vector2f q(p.x() - ox, p.y() - oy);
    const int cx = static_cast<int>(std::floor(q.x() / res));
    const int cy = static_cast<int>(std::floor(q.y() / res));
    if (cx < 0 || cx >= width || cy < 0 || cy >= height) {
      in_bounds = false;
      break;
    }
    local_pts.push_back(q);
  }
  if (!in_bounds) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "MinimumSnapSmoother: path leaves costmap; keeping original path");
    return true;
  }

  MinimumSnap::Map map_mat(height, width);
  std::copy(map_data.begin(), map_data.end(), map_mat.data());
  MinimumSnap ms;
  ms.setOrder(6);
  ms.setMaxDx(3);
  ms.setDt(0.1f);
  const double limit = max_time.seconds() > 0.0 ? max_time.seconds() : time_limit_;
  ms.setTL(std::max(0.05, limit));
  ms.setStrictCollision(strict_collision_);
  ms.setMap(map_mat, res, 0.f, 0.f);

  MinimumSnap::SolveInput input;
  input.setPath(local_pts);
  input.setCollisionCheckIter(collision_iterations_);
  input.setMaxSpeed(static_cast<float>(max_speed_));
  input.setMaxAcc(static_cast<float>(max_acc_));
  input.setMaxCorridorRange(static_cast<float>(corridor_range_));
  input.setCorridorShrink(0.0f);
  input.setNormTime(norm_time_);
  input.setBackend(MinimumSnap::Backend::OSQPCorridor);
  if (constrain_init_velocity_) {
    input.setInitVel({0.f, 0.f});
  }
  const double t_ms0 = now_s();
  auto result = ms.solve(input);
  const double solve_ms = (now_s() - t_ms0) * 1e3;
  if (!result.success || result.path.size() < 2) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "MinimumSnapSmoother: solve failed (failure=%d iter=%d), keeping original path",
      static_cast<int>(result.failure), result.iter);
    return true;
  }

  // Reject a result that moves the endpoints noticeably away from the plan.
  const float ep0 = (result.path.front() -
    Eigen::Vector2f(world_pts.front().x() - ox, world_pts.front().y() - oy)).norm();
  const float ep1 = (result.path.back() -
    Eigen::Vector2f(world_pts.back().x() - ox, world_pts.back().y() - oy)).norm();
  if (!std::isfinite(ep0) || !std::isfinite(ep1) || ep0 > 0.15f || ep1 > 0.15f) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "MinimumSnapSmoother: endpoint moved (%.3f, %.3f m), keeping original path", ep0, ep1);
    return true;
  }

  nav_msgs::msg::Path smoothed;
  smoothed.header = path.header;
  const size_t n = result.path.size();
  smoothed.poses.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = static_cast<double>(result.path[i].x() + ox);
    ps.pose.position.y = static_cast<double>(result.path[i].y() + oy);
    ps.pose.position.z = 0.0;
    Eigen::Vector2f d(1.f, 0.f);
    if (i + 1 < n) {
      d = result.path[i + 1] - result.path[i];
    } else if (i > 0) {
      d = result.path[i] - result.path[i - 1];
    }
    if (d.norm() > 1e-6f) {
      const double yaw = std::atan2(d.y(), d.x());
      ps.pose.orientation.z = std::sin(yaw * 0.5);
      ps.pose.orientation.w = std::cos(yaw * 0.5);
    } else {
      ps.pose.orientation.w = 1.0;
    }
    smoothed.poses.push_back(ps);
  }
  const double in_len = polyline_length(world_pts);
  const double out_len = polyline_length(result.path);
  path = std::move(smoothed);
  RCLCPP_INFO(
    node_->get_logger(),
    "MinimumSnapSmoother: in=%zu ctrl=%zu out=%zu len=%.2f->%.2f solve=%.2fms "
    "total=%.2fms iter=%d",
    world_pts.size(), local_pts.size(), path.poses.size(), in_len, out_len,
    solve_ms, (now_s() - t0) * 1e3, result.iter);
  return true;
}
}  // namespace pb_minimum_snap_smoother

PLUGINLIB_EXPORT_CLASS(pb_minimum_snap_smoother::MinimumSnapSmoother, nav2_core::Smoother)
