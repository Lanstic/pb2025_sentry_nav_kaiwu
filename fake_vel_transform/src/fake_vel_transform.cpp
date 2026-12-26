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

#include "fake_vel_transform/fake_vel_transform.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fake_vel_transform
{

constexpr double EPSILON = 1e-5;
constexpr double CONTROLLER_TIMEOUT = 0.5;
constexpr auto ODOMETRY_TIMEOUT = std::chrono::milliseconds(500);
constexpr auto VELOCITY_TIMEOUT = std::chrono::milliseconds(250);
constexpr auto CHASSIS_JOINT_TIMEOUT = std::chrono::milliseconds(300);
// Match the short forward-gap tolerance in sensor_scan_generation.
constexpr int64_t MAX_CHASSIS_TF_LEAD_NS = 50000000;
constexpr int64_t ODOMETRY_WINDOW_NS = 250000000;
constexpr int64_t ODOMETRY_MIN_WINDOW_NS = 120000000;
constexpr auto CHASSIS_MOTION_TIMEOUT = std::chrono::milliseconds(100);

FakeVelTransform::FakeVelTransform(const rclcpp::NodeOptions & options)
: Node("fake_vel_transform", options)
{
  RCLCPP_INFO(get_logger(), "Start FakeVelTransform!");

  this->declare_parameter<std::string>("robot_base_frame", "gimbal_link");
  this->declare_parameter<std::string>("fake_robot_base_frame", "gimbal_link_fake");
  this->declare_parameter<std::string>("odom_topic", "odom");
  this->declare_parameter<std::string>("local_plan_topic", "local_plan");
  this->declare_parameter<std::string>("cmd_spin_topic", "cmd_spin");
  this->declare_parameter<std::string>("input_cmd_vel_topic", "");
  this->declare_parameter<std::string>("output_cmd_vel_topic", "");
  this->declare_parameter<float>("init_spin_speed", 0.0);
  this->declare_parameter<bool>("spin_while_moving", false);
  this->declare_parameter<bool>("always_spin", false);

  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("fake_robot_base_frame", fake_robot_base_frame_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("local_plan_topic", local_plan_topic_);
  this->get_parameter("cmd_spin_topic", cmd_spin_topic_);
  this->get_parameter("input_cmd_vel_topic", input_cmd_vel_topic_);
  this->get_parameter("output_cmd_vel_topic", output_cmd_vel_topic_);
  this->get_parameter("init_spin_speed", spin_speed_);
  this->get_parameter("spin_while_moving", spin_while_moving_);
  this->get_parameter("always_spin", always_spin_);
  this->declare_parameter<std::string>("imu_topic", "livox/imu_rotated");
  this->get_parameter("imu_topic", imu_topic_);
  world_cmd_latency_s_ = this->declare_parameter<double>("world_cmd_latency_s", 0.10);
  param_callback_ = this->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & parameter : params) {
        if (parameter.get_name() == "world_cmd_latency_s") {
          const double value = parameter.as_double();
          if (!std::isfinite(value) || value < 0.0 || value > 0.5) {
            result.successful = false;
            result.reason = "world_cmd_latency_s must be in [0, 0.5]";
          } else {
            world_cmd_latency_s_.store(value);
          }
        }
      }
      return result;
    });
  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    imu_topic_, rclcpp::SensorDataQoS(),
    std::bind(&FakeVelTransform::imuCallback, this, std::placeholders::_1));

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  chassis_frame_ = declare_parameter<std::string>("chassis_frame", "");
  base_frame_mode_ = declare_parameter<std::string>("base_frame_mode", "chassis");
  if (base_frame_mode_ != "chassis" && base_frame_mode_ != "gimbal" &&
    base_frame_mode_ != "world")
  {
    throw std::invalid_argument("base_frame_mode must be 'chassis', 'gimbal' or 'world'");
  }
  if (!chassis_frame_.empty()) {
    if (!spin_while_moving_ || always_spin_ || spin_speed_ != 0.0f ||
      chassis_frame_ == robot_base_frame_ || chassis_frame_ == fake_robot_base_frame_)
    {
      throw std::invalid_argument(
              "Chassis frame requires a distinct frame, odometry-gated commands and zero spin");
    }
    if ((base_frame_mode_ == "gimbal" || base_frame_mode_ == "world") &&
      fake_robot_base_frame_ == robot_base_frame_)
    {
      throw std::invalid_argument(
              "Gimbal/world base frame mode requires a distinct fake frame");
    }
    const auto joint_topic =
      declare_parameter<std::string>("chassis_joint_topic", "serial/gimbal_joint_state");
    chassis_yaw_joint_ =
      declare_parameter<std::string>("chassis_yaw_joint", "gimbal_yaw_odom_joint");
    chassis_joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_topic, 10,
      std::bind(&FakeVelTransform::chassisJointCallback, this, std::placeholders::_1));
    const auto motion_topic = declare_parameter<std::string>("chassis_motion_topic", "");
    if (!motion_topic.empty()) {
      chassis_motion_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        motion_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
          if (std::isfinite(msg->linear.x) && std::isfinite(msg->linear.y)) {
            chassis_motion_ = msg;
            last_chassis_motion_received_ = std::chrono::steady_clock::now();
          } else {
            chassis_motion_.reset();
          }
        });
    }
  }

  cmd_vel_chassis_pub_ =
    this->create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 1);
  spin_keepalive_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&FakeVelTransform::spinKeepAliveCallback, this));

  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    input_cmd_vel_topic_, 10,
    std::bind(&FakeVelTransform::cmdVelCallback, this, std::placeholders::_1));

  odom_sub_filter_.subscribe(this, odom_topic_);
  odom_sub_filter_.registerCallback(
    std::bind(&FakeVelTransform::odometryCallback, this, std::placeholders::_1));

  if (spin_while_moving_) {
    fake_odometry_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odometry_fake", 10);
  } else {
    cmd_spin_sub_ = this->create_subscription<example_interfaces::msg::Float32>(
      cmd_spin_topic_, 1, std::bind(&FakeVelTransform::cmdSpinCallback, this, std::placeholders::_1));
    local_plan_sub_filter_.subscribe(this, local_plan_topic_);
    local_plan_sub_filter_.registerCallback(
      std::bind(&FakeVelTransform::localPlanCallback, this, std::placeholders::_1));

    // Humble publishes an unstamped Twist. Pair the odometry and path timestamps
    // to approximate the timestamp of the legacy controller's velocity command.
    sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
      SyncPolicy(100), odom_sub_filter_, local_plan_sub_filter_);
    sync_->registerCallback(
      std::bind(&FakeVelTransform::syncCallback, this, std::placeholders::_1, std::placeholders::_2));
  }

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(20), std::bind(&FakeVelTransform::timerCallback, this));
}

void FakeVelTransform::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  if (base_frame_mode_ == "world" && std::isfinite(msg->angular_velocity.z)) {
    // Low-latency lidar/gimbal gyro used to extrapolate the world-mode gimbal
    // yaw from the delayed odometry sample to command execution time.
    const double rate = std::clamp(msg->angular_velocity.z, -10.0, 10.0);
    imu_yaw_rate_ += 0.2 * (rate - imu_yaw_rate_);
    last_imu_wall_ = std::chrono::steady_clock::now();
    imu_ready_ = true;
  }
  if (!chassis_frame_.empty()) {
    return;
  }
  const rclcpp::Time stamp(msg->header.stamp);
  if (imu_ready_) {
    const double dt = (stamp - last_imu_stamp_).seconds();
    if (dt > 1e-4 && dt < 0.1) {
      current_robot_base_angle_ += msg->angular_velocity.z * dt;
    }
  }
  last_imu_stamp_ = stamp;
  last_imu_wall_ = std::chrono::steady_clock::now();
  imu_ready_ = true;
}

void FakeVelTransform::chassisJointCallback(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
{
  const auto joint = std::find(msg->name.begin(), msg->name.end(), chassis_yaw_joint_);
  const auto index = static_cast<size_t>(joint - msg->name.begin());
  if (joint == msg->name.end() || index >= msg->position.size() ||
    !std::isfinite(msg->position[index]))
  {
    last_chassis_joint_received_ = {};
    return;
  }

  const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
  if (stamp <= last_chassis_joint_stamp_) {
    return;
  }
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = msg->header.stamp;
  transform.header.frame_id = chassis_frame_;
  transform.child_frame_id = robot_base_frame_;
  tf2::Quaternion rotation;
  const double yaw = msg->position[index];
  rotation.setRPY(0.0, 0.0, yaw);
  transform.transform.rotation = tf2::toMsg(rotation);
  if (chassis_joint_tf_.setTransform(transform, get_name())) {
    last_chassis_joint_stamp_ = stamp;
    last_chassis_joint_received_ = std::chrono::steady_clock::now();
    chassis_joint_yaw_ = yaw;
    tf_broadcaster_->sendTransform(transform);
  }
}

void FakeVelTransform::cmdSpinCallback(const example_interfaces::msg::Float32::SharedPtr msg)
{
  spin_speed_ = msg->data;
}

void FakeVelTransform::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  if (spin_while_moving_) {
    const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
    const auto yaw = tf2::getYaw(msg->pose.pose.orientation);
    const auto & p = msg->pose.pose.position;
    if (stamp > last_odometry_stamp_ && std::isfinite(yaw) &&
      std::isfinite(p.x) && std::isfinite(p.y))
    {
      const auto received = std::chrono::steady_clock::now();
      double stamp_age_s =
        (this->get_clock()->now() - rclcpp::Time(msg->header.stamp)).seconds();
      if (!std::isfinite(stamp_age_s) || stamp_age_s < 0.0) {
        stamp_age_s = 0.0;
      }
      stamp_age_s = std::min(stamp_age_s, 0.35);
      const double odom_rate = msg->twist.twist.angular.z;
      if (std::isfinite(odom_rate)) {
        const double rate = std::clamp(odom_rate, -10.0, 10.0);
        odom_yaw_rate_ += 0.5 * (rate - odom_yaw_rate_);
      }
      if (received - last_odometry_received_ > ODOMETRY_TIMEOUT ||
        stamp - last_odometry_stamp_ > 500000000)
      {
        odometry_history_.clear();
      }
      // 补偿角以 IMU(200 Hz) 积分为主：4 rad/s 自转时 /odometry 的 yaw 存在
      // 尖峰（实测 P99 可达 100+ rad/s），直接采用会把指令方向带偏。
      // odom 只做慢速修正（吸收 IMU 零偏），大跳变直接忽略。
      const bool imu_fresh =
        last_imu_wall_ != std::chrono::steady_clock::time_point{} &&
        std::chrono::steady_clock::now() - last_imu_wall_ < std::chrono::milliseconds(300);
      if (!chassis_frame_.empty()) {
        double joint_at_odom = 0.0;
        try {
          const auto transform = chassis_joint_tf_.lookupTransform(
            chassis_frame_, robot_base_frame_, tf2::TimePoint(std::chrono::nanoseconds(stamp)));
          joint_at_odom = tf2::getYaw(transform.transform.rotation);
        } catch (const tf2::TransformException & ex) {
          const auto lead = stamp - last_chassis_joint_stamp_;
          if (last_chassis_joint_received_ == std::chrono::steady_clock::time_point{} ||
            lead <= 0 || lead > MAX_CHASSIS_TF_LEAD_NS)
          {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000, "No chassis yaw at odometry time: %s", ex.what());
            return;
          }
          joint_at_odom = chassis_joint_yaw_;
        }
        if (base_frame_mode_ == "gimbal") {
          // Keep the Nav2 base frame aligned with the gimbal.
          current_robot_base_angle_ = 0.0;
          feedback_joint_yaw_ = joint_at_odom;
        } else if (base_frame_mode_ == "world") {
          // Keep the Nav2 base frame world-fixed even while the gimbal sweeps
          // for auto-aim. Commands are rotated into the gimbal frame at
          // execution time using the latest gimbal yaw, so gimbal rotation and
          // command latency no longer rotate the requested world velocity.
          current_robot_base_angle_ = yaw;
          feedback_joint_yaw_ = joint_at_odom - yaw;
        } else {
          current_robot_base_angle_ = joint_at_odom;
          feedback_joint_yaw_ = 0.0;
        }
      } else if (imu_fresh) {
        double err = yaw - current_robot_base_angle_;
        while (err > 3.141592653589793) err -= 6.283185307179586;
        while (err < -3.141592653589793) err += 6.283185307179586;
        if (std::fabs(err) < 0.5) {
          current_robot_base_angle_ += 0.15 * err;
        }
      } else {
        current_robot_base_angle_ = yaw;  // IMU 断流时退回 odom
      }
      last_odometry_stamp_ = stamp;
      last_odometry_yaw_ = yaw;
      last_odometry_stamp_age_s_ = stamp_age_s;
      has_odometry_yaw_ = true;
      last_odometry_received_ = received;
      // Match the upstream odom-to-base transform's measurement time.
      publishTransform(rclcpp::Time(msg->header.stamp));
      publishFakeOdometry(*msg, stamp);
    }
    return;
  }

  if ((rclcpp::Clock().now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) {
    current_robot_base_angle_ = tf2::getYaw(msg->pose.pose.orientation);
  }
}

void FakeVelTransform::publishFakeOdometry(
  const nav_msgs::msg::Odometry & odometry, int64_t stamp)
{
  const auto & position = odometry.pose.pose.position;
  odometry_history_.push_back({stamp, position.x, position.y});
  while (odometry_history_.size() > 1 &&
    stamp - odometry_history_[1].stamp >= ODOMETRY_WINDOW_NS)
  {
    odometry_history_.pop_front();
  }

  auto output = odometry;
  output.child_frame_id = fake_robot_base_frame_;
  tf2::Quaternion physical_orientation;
  tf2::fromMsg(odometry.pose.pose.orientation, physical_orientation);
  tf2::Quaternion remove_yaw;
  remove_yaw.setRPY(0.0, 0.0, -current_robot_base_angle_);
  const auto fake_orientation = physical_orientation * remove_yaw;
  output.pose.pose.orientation = tf2::toMsg(fake_orientation);
  output.twist.twist = geometry_msgs::msg::Twist();

  const auto & oldest = odometry_history_.front();
  const auto elapsed_ns = stamp - oldest.stamp;
  // In chassis mode the fake frame is aligned with the wheel feedback axes.
  // In gimbal mode the fake frame keeps the gimbal's world orientation, so the
  // chassis-frame wheel feedback must be rotated into the gimbal frame.
  if (chassis_motion_ &&
    std::chrono::steady_clock::now() - last_chassis_motion_received_ <= CHASSIS_MOTION_TIMEOUT)
  {
    const double mx = chassis_motion_->linear.x;
    const double my = chassis_motion_->linear.y;
    if (base_frame_mode_ == "gimbal" || base_frame_mode_ == "world") {
      const double c = std::cos(feedback_joint_yaw_);
      const double s = std::sin(feedback_joint_yaw_);
      output.twist.twist.linear.x = mx * c + my * s;
      output.twist.twist.linear.y = -mx * s + my * c;
    } else {
      output.twist.twist.linear.x = mx;
      output.twist.twist.linear.y = my;
    }
  } else if (elapsed_ns >= ODOMETRY_MIN_WINDOW_NS) {
    const double seconds = elapsed_ns * 1e-9;
    const auto yaw = tf2::getYaw(fake_orientation);
    const double dx = position.x - oldest.x;
    const double dy = position.y - oldest.y;
    output.twist.twist.linear.x = (dx * std::cos(yaw) + dy * std::sin(yaw)) / seconds;
    output.twist.twist.linear.y = (-dx * std::sin(yaw) + dy * std::cos(yaw)) / seconds;
  }
  fake_odometry_pub_->publish(output);
}

void FakeVelTransform::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  if (spin_while_moving_) {
    // MPPI does not publish the legacy local_plan timestamp. Use fresh odometry
    // directly and do not retain a command that could be replayed after stopping.
    last_velocity_received_ = std::chrono::steady_clock::now();
    if (
      last_velocity_received_ - last_odometry_received_ > ODOMETRY_TIMEOUT ||
      (!chassis_frame_.empty() &&
      last_velocity_received_ - last_chassis_joint_received_ > CHASSIS_JOINT_TIMEOUT) ||
      !std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y))
    {
      fixed_motion_active_ = false;
      cmd_vel_chassis_pub_->publish(geometry_msgs::msg::Twist());
      return;
    }

    double world_cmd_yaw = current_robot_base_angle_;
    if (base_frame_mode_ == "world" && has_odometry_yaw_) {
      // The odometry sample and the relay/firmware path both add latency.
      // Extrapolate the gimbal yaw with the low-latency IMU rate so the
      // firmware's R(+joint) rotation cancels the gimbal yaw at execution
      // time, not at the stale odometry timestamp.
      const auto received_age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_odometry_received_).count();
      double age = last_odometry_stamp_age_s_ + std::max(0.0, received_age);
      if (!std::isfinite(age) || age < 0.0) {
        age = 0.0;
      }
      age = std::min(age, 0.35);
      const bool imu_fresh =
        imu_ready_ && last_imu_wall_ != std::chrono::steady_clock::time_point{} &&
        std::chrono::steady_clock::now() - last_imu_wall_ < std::chrono::milliseconds(300);
      const double rate = imu_fresh ? imu_yaw_rate_ : odom_yaw_rate_;
      const double latency = std::clamp(world_cmd_latency_s_.load(), 0.0, 0.4);
      const double lead = std::min(0.5, age + latency);
      world_cmd_yaw = last_odometry_yaw_ + rate * lead;
    }
    const double yaw_diff = (base_frame_mode_ == "gimbal") ? 0.0 :
      (base_frame_mode_ == "world" ? world_cmd_yaw :
      (chassis_frame_.empty() ? current_robot_base_angle_ : chassis_joint_yaw_));
    const auto command = transformVelocity(msg, yaw_diff);
    fixed_motion_active_ = command.linear.x != 0.0 || command.linear.y != 0.0;
    cmd_vel_chassis_pub_->publish(command);
    return;
  }

  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  const bool is_zero_vel = std::abs(msg->linear.x) < EPSILON && std::abs(msg->linear.y) < EPSILON &&
                           std::abs(msg->angular.z) < EPSILON;
  if (
    is_zero_vel ||
    (rclcpp::Clock().now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) {
    // If received velocity cannot be synchronized, publish it directly
    auto aft_tf_vel = transformVelocity(msg, current_robot_base_angle_);
    cmd_vel_chassis_pub_->publish(aft_tf_vel);
  } else {
    latest_cmd_vel_ = msg;
  }
}

void FakeVelTransform::localPlanCallback(const nav_msgs::msg::Path::ConstSharedPtr & /*msg*/)
{
  // Consider nav2_controller_server is activated when receiving local_plan
  last_controller_activate_time_ = rclcpp::Clock().now();
}

void FakeVelTransform::syncCallback(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odom_msg,
  const nav_msgs::msg::Path::ConstSharedPtr & /*local_plan_msg*/)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  geometry_msgs::msg::Twist::SharedPtr current_cmd_vel;
  {
    if (!latest_cmd_vel_) {
      return;
    }
    current_cmd_vel = latest_cmd_vel_;
  }

  current_robot_base_angle_ = tf2::getYaw(odom_msg->pose.pose.orientation);
  float yaw_diff = current_robot_base_angle_;
  geometry_msgs::msg::Twist aft_tf_vel = transformVelocity(current_cmd_vel, yaw_diff);

  cmd_vel_chassis_pub_->publish(aft_tf_vel);
}

void FakeVelTransform::timerCallback()
{
  if (spin_while_moving_) {
    const auto now = std::chrono::steady_clock::now();
    const bool odometry_is_fresh = now - last_odometry_received_ <= ODOMETRY_TIMEOUT;
    if (fixed_motion_active_ && (!odometry_is_fresh ||
      now - last_velocity_received_ > VELOCITY_TIMEOUT ||
      (!chassis_frame_.empty() && now - last_chassis_joint_received_ > CHASSIS_JOINT_TIMEOUT)))
    {
      cmd_vel_chassis_pub_->publish(geometry_msgs::msg::Twist());
      fixed_motion_active_ = false;
    }
    return;
  }

  publishTransform(this->get_clock()->now());
}

void FakeVelTransform::publishTransform(const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = stamp;
  t.header.frame_id = robot_base_frame_;
  t.child_frame_id = fake_robot_base_frame_;
  tf2::Quaternion q;
  q.setRPY(0, 0, -current_robot_base_angle_);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}

geometry_msgs::msg::Twist FakeVelTransform::transformVelocity(
  const geometry_msgs::msg::Twist::SharedPtr & twist, float yaw_diff)
{
  geometry_msgs::msg::Twist aft_tf_vel;
  if (spin_while_moving_) {
    const bool moving = std::hypot(twist->linear.x, twist->linear.y) > EPSILON;
    aft_tf_vel.angular.z = (moving || always_spin_) ? spin_speed_ : 0.0;
  } else {
    aft_tf_vel.angular.z = twist->angular.z + spin_speed_;
  }
  aft_tf_vel.linear.x = twist->linear.x * cos(yaw_diff) + twist->linear.y * sin(yaw_diff);
  aft_tf_vel.linear.y = -twist->linear.x * sin(yaw_diff) + twist->linear.y * cos(yaw_diff);
  return aft_tf_vel;
}

void FakeVelTransform::spinKeepAliveCallback()
{
  // 全程自转：控制器没有下发（停车/未开始导航）时，仍按 spin_speed_ 让底盘自转。
  if (!spin_while_moving_ || !always_spin_) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (
    last_velocity_received_ != std::chrono::steady_clock::time_point{} &&
    now - last_velocity_received_ < std::chrono::milliseconds(200))
  {
    return;  // 控制器正在下发，交给 cmdVelCallback
  }
  geometry_msgs::msg::Twist keep_alive;
  keep_alive.angular.z = spin_speed_;
  cmd_vel_chassis_pub_->publish(keep_alive);
  fixed_motion_active_ = false;
}

}  // namespace fake_vel_transform

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransform)
