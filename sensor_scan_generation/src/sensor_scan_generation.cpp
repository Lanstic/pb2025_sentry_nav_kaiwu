// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "sensor_scan_generation/sensor_scan_generation.hpp"

#include <algorithm>
#include <cmath>

#include "pcl_ros/transforms.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sensor_scan_generation
{

constexpr int64_t MAX_TF_LEAD_NS = 150000000;
// Cap the extrapolated joint rotation when only a slightly stale TF is available.
constexpr double MAX_TF_EXTRAPOLATION_RAD = 0.8;

SensorScanGenerationNode::SensorScanGenerationNode(const rclcpp::NodeOptions & options)
: Node("sensor_scan_generation", options)
{
  this->declare_parameter<std::string>("lidar_frame", "");
  this->declare_parameter<std::string>("base_frame", "");
  this->declare_parameter<std::string>("robot_base_frame", "");
  this->declare_parameter<std::string>("yaw_offset_topic", "/nav_yaw_offset");

  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("yaw_offset_topic", yaw_offset_topic_);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  pub_laser_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("sensor_scan", 2);

  // 小陀螺期间由 nav_yaw_offset 发布，用于冻结导航看到的朝向
  yaw_offset_sub_ = this->create_subscription<std_msgs::msg::Float64>(
    yaw_offset_topic_, 20,
    [this](const std_msgs::msg::Float64::SharedPtr msg) { yaw_offset_ = msg->data; });
  pub_chassis_odometry_ = this->create_publisher<nav_msgs::msg::Odometry>("odometry", 2);

  this->declare_parameter<double>("odom_publish_rate_hz", 50.0);
  const double odom_rate = this->get_parameter("odom_publish_rate_hz").as_double();
  if (odom_rate > 1.0) {
    odom_pub_period_s_ = 1.0 / odom_rate;
  }
  odometry_only_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "lidar_odometry", rclcpp::SensorDataQoS(),
    std::bind(&SensorScanGenerationNode::odometryHandler, this, std::placeholders::_1));

  rmw_qos_profile_t qos_profile = {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    1,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    RMW_QOS_DEADLINE_DEFAULT,
    RMW_QOS_LIFESPAN_DEFAULT,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
    false};

  odometry_sub_.subscribe(this, "lidar_odometry", qos_profile);
  laser_cloud_sub_.subscribe(this, "registered_scan", qos_profile);

  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(8000), odometry_sub_, laser_cloud_sub_);
  sync_->registerCallback(
    std::bind(
      &SensorScanGenerationNode::laserCloudAndOdometryHandler, this, std::placeholders::_1,
      std::placeholders::_2));
}

void SensorScanGenerationNode::odometryHandler(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odometry_msg)
{
  const rclcpp::Time pose_stamp(odometry_msg->header.stamp);
  if (has_odom_pub_ && (pose_stamp - last_odom_pub_stamp_).seconds() < odom_pub_period_s_) {
    return;  // 节流到 odom_publish_rate_hz
  }

  tf2::Transform tf_lidar_to_chassis;
  tf2::Transform tf_lidar_to_robot_base;
  tf2::Transform tf_odom_to_chassis;
  tf2::Transform tf_odom_to_robot_base;
  tf2::Transform tf_odom_to_lidar;
  tf2::fromMsg(odometry_msg->pose.pose, tf_odom_to_lidar);
  if (
    !getTransform(lidar_frame_, robot_base_frame_, pose_stamp, tf_lidar_to_robot_base) ||
    !getTransform(lidar_frame_, base_frame_, pose_stamp, tf_lidar_to_chassis))
  {
    return;
  }
  tf_odom_to_chassis = tf_odom_to_lidar * tf_lidar_to_chassis;
  tf_odom_to_robot_base = tf_odom_to_lidar * tf_lidar_to_robot_base;

  if (std::fabs(yaw_offset_) > 1e-6) {
    tf2::Quaternion q_offset;
    q_offset.setRPY(0.0, 0.0, yaw_offset_);
    tf_odom_to_chassis.setRotation(q_offset * tf_odom_to_chassis.getRotation());
    tf_odom_to_robot_base.setRotation(q_offset * tf_odom_to_robot_base.getRotation());
  }

  publishTransform(tf_odom_to_chassis, odometry_msg->header.frame_id, base_frame_, pose_stamp);
  publishOdometry(
    tf_odom_to_robot_base, odometry_msg->header.frame_id, robot_base_frame_, pose_stamp);
  last_odom_pub_stamp_ = pose_stamp;
  has_odom_pub_ = true;
}

void SensorScanGenerationNode::laserCloudAndOdometryHandler(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odometry_msg,
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & pcd_msg)
{
  // TF 与 /odometry 已由 odometryHandler 独立发布（不依赖扫描），
  // 这里只负责把点云转换到雷达系发给下游，扫描卡顿不再影响里程计。
  tf2::Transform tf_odom_to_lidar;
  tf2::fromMsg(odometry_msg->pose.pose, tf_odom_to_lidar);

  sensor_msgs::msg::PointCloud2 out;
  pcl_ros::transformPointCloud(lidar_frame_, tf_odom_to_lidar.inverse(), *pcd_msg, out);
  pub_laser_cloud_->publish(out);
}

bool SensorScanGenerationNode::getTransform(
  const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & time,
  tf2::Transform & out)
{
  const auto key = std::make_pair(target_frame, source_frame);
  auto observe = [&](const geometry_msgs::msg::TransformStamped & msg) {
    const rclcpp::Time stamp(msg.header.stamp);
    const double yaw = tf2::getYaw(msg.transform.rotation);
    auto & state = tf_rate_state_[key];
    const double dt = (stamp - state.stamp).seconds();
    if (state.valid && dt > 0.004 && dt < 0.5) {
      const double dyaw = std::atan2(std::sin(yaw - state.yaw), std::cos(yaw - state.yaw));
      state.rate = dyaw / dt;
    }
    state.valid = true;
    state.stamp = stamp;
    state.yaw = yaw;
  };
  try {
    const auto transform_stamped = tf_buffer_->lookupTransform(target_frame, source_frame, time);
    tf2::fromMsg(transform_stamped.transform, out);
    observe(transform_stamped);
    return true;
  } catch (const tf2::TransformException & exact_error) {
    // The joint TF from the encoder usually arrives a few milliseconds after
    // the odometry timestamp. Extrapolate the latest TF by its measured yaw
    // rate instead of holding a fixed 40 ms stale joint angle (which caused a
    // ~10 degree base-frame error during fast reverse gimbal search).
    try {
      const auto latest = tf_buffer_->lookupTransform(
        target_frame, source_frame, tf2::TimePointZero);
      const rclcpp::Time latest_stamp(latest.header.stamp);
      if (latest_stamp.nanoseconds() == 0) {
        // Static transform (e.g. gimbal_yaw -> front_mid360).
        tf2::fromMsg(latest.transform, out);
        return true;
      }
      const double lead_s = (time - latest_stamp).seconds();
      if (std::fabs(lead_s) <= MAX_TF_LEAD_NS * 1e-9) {
        tf2::fromMsg(latest.transform, out);
        auto & state = tf_rate_state_[key];
        const double rate = state.valid ? state.rate : 0.0;
        observe(latest);
        const double delta = std::clamp(
          rate * lead_s, -MAX_TF_EXTRAPOLATION_RAD, MAX_TF_EXTRAPOLATION_RAD);
        if (std::fabs(delta) > 1e-6) {
          tf2::Quaternion correction;
          correction.setRPY(0.0, 0.0, delta);
          out = tf2::Transform(correction, tf2::Vector3(0.0, 0.0, 0.0)) * out;
        }
        return true;
      }
    } catch (const tf2::TransformException &) {
    }
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "TF lookup %s->%s failed: %s. Skipping this cycle.",
      target_frame.c_str(), source_frame.c_str(), exact_error.what());
    return false;
  }
}

void SensorScanGenerationNode::publishTransform(
  const tf2::Transform & transform, const std::string & parent_frame,
  const std::string & child_frame, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = stamp;
  transform_msg.header.frame_id = parent_frame;
  transform_msg.child_frame_id = child_frame;
  transform_msg.transform = tf2::toMsg(transform);
  br_->sendTransform(transform_msg);
}

void SensorScanGenerationNode::publishOdometry(
  const tf2::Transform & transform, std::string parent_frame, const std::string & child_frame,
  const rclcpp::Time & stamp)
{
  nav_msgs::msg::Odometry out;
  out.header.stamp = stamp;
  out.header.frame_id = parent_frame;
  out.child_frame_id = child_frame;

  const auto & origin = transform.getOrigin();
  out.pose.pose.position.x = origin.x();
  out.pose.pose.position.y = origin.y();
  out.pose.pose.position.z = origin.z();
  out.pose.pose.orientation = tf2::toMsg(transform.getRotation());

  // Use measurement timestamps and admit samples exactly at the publish period.
  const double dt = has_previous_ ? (stamp - previous_stamp_).seconds() : 0.0;

  if (has_previous_ && dt >= odom_pub_period_s_ && dt < 1.0) {
    // Odometry pose is in the parent frame and twist is in the child frame.
    const auto linear_velocity = tf2::quatRotate(
      transform.getRotation().inverse(),
      (transform.getOrigin() - previous_transform_.getOrigin()) / dt);

    auto q_diff = previous_transform_.getRotation().inverse() * transform.getRotation();
    if (q_diff.w() < 0.0) {
      q_diff.setValue(-q_diff.x(), -q_diff.y(), -q_diff.z(), -q_diff.w());
    }
    q_diff.normalize();
    const auto angular_velocity = q_diff.getAxis() * q_diff.getAngle() / dt;

    out.twist.twist.linear.x = linear_velocity.x();
    out.twist.twist.linear.y = linear_velocity.y();
    out.twist.twist.linear.z = linear_velocity.z();
    out.twist.twist.angular.x = angular_velocity.x();
    out.twist.twist.angular.y = angular_velocity.y();
    out.twist.twist.angular.z = angular_velocity.z();
  }

  previous_transform_ = transform;
  previous_stamp_ = stamp;
  has_previous_ = true;

  pub_chassis_odometry_->publish(out);
}

}  // namespace sensor_scan_generation

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(sensor_scan_generation::SensorScanGenerationNode)
