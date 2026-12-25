#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sentry_decision_msgs/msg/referee_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "sentry_decision/bt_nodes.hpp"
#include "sentry_decision/decision_context.hpp"

namespace sentry_decision
{
namespace
{

std::string expandUserPath(std::string path)
{
  if (path.size() >= 2 && path[0] == '~' && (path[1] == '/' || path[1] == '\\')) {
    const char * home = std::getenv("HOME");
    if (home != nullptr) {
      path = std::string(home) + path.substr(1);
    }
  }
  return path;
}

}  // namespace

class SentryDecisionNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using RefereeState = sentry_decision_msgs::msg::RefereeState;

  SentryDecisionNode()
  : Node("sentry_decision")
  {
    region_file_ = declare_parameter<std::string>("region_file", "");
    waypoint_file_ = declare_parameter<std::string>("waypoint_file", "");
    bt_xml_ = declare_parameter<std::string>("bt_xml", "");
    referee_topic_ = declare_parameter<std::string>("referee_topic", "/referee_state");
    goal_blocked_topic_ = declare_parameter<std::string>("goal_blocked_topic", "/goal_blocked");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_footprint");
    default_wait_sec_ = declare_parameter<double>("default_wait_sec", 2.0);
    require_referee_ = declare_parameter<bool>("require_referee", true);
    groot_port_ = declare_parameter<int>("groot_port", 5555);
    tick_hz_ = declare_parameter<double>("tick_hz", 20.0);
    spin_mode_topic_ = declare_parameter<std::string>("spin_mode_topic", "/spin_mode_request");
    spin_feedback_topic_ = declare_parameter<std::string>(
      "spin_feedback_topic", "/chassis_observation");
    spin_motion_topic_ = declare_parameter<std::string>(
      "spin_motion_topic", "/serial/robot_motion");
    spin_feedback_index_ = declare_parameter<int>("spin_feedback_index", 1);
    spin_region_ = declare_parameter<std::string>("spin_region", "gain_region");
    spin_normal_mode_ = declare_parameter<int>("spin_normal_mode", 2);
    spin_high_mode_ = declare_parameter<int>("spin_high_mode", 4);
    spin_down_threshold_rad_s_ = declare_parameter<double>(
      "spin_down_threshold_rad_s", 3.4);
    spin_down_hold_s_ = declare_parameter<double>("spin_down_hold_s", 0.25);
    spin_feedback_timeout_s_ = declare_parameter<double>("spin_feedback_timeout_s", 0.6);
    spin_region_wait_sec_ = declare_parameter<double>("spin_region_wait_sec", 5.0);
    autoaim_engaged_topic_ = declare_parameter<std::string>(
      "autoaim_engaged_topic", "/autoaim/engaged");
    autoaim_engaged_timeout_s_ = declare_parameter<double>(
      "autoaim_engaged_timeout_s", 0.6);

    region_file_ = expandUserPath(region_file_);
    waypoint_file_ = expandUserPath(waypoint_file_);
    bt_xml_ = expandUserPath(bt_xml_);
    if (region_file_.empty()) {
      throw std::runtime_error("parameter 'region_file' is required");
    }
    if (waypoint_file_.empty()) {
      throw std::runtime_error("parameter 'waypoint_file' is required");
    }
    if (bt_xml_.empty()) {
      bt_xml_ = ament_index_cpp::get_package_share_directory("sentry_decision") +
        "/behavior_trees/sentry_decision.xml";
    }
    if (!std::filesystem::exists(bt_xml_)) {
      throw std::runtime_error("behavior tree XML not found: " + bt_xml_);
    }

    context_ = std::make_shared<DecisionContext>();
    context_->default_wait_s = default_wait_sec_;
    context_->require_referee = require_referee_;
    context_->spin_region = spin_region_;
    context_->spin_normal_mode = static_cast<uint8_t>(spin_normal_mode_);
    context_->spin_high_mode = static_cast<uint8_t>(spin_high_mode_);
    context_->spin_down_threshold_rad_s = spin_down_threshold_rad_s_;
    context_->spin_down_hold_s = spin_down_hold_s_;
    context_->spin_feedback_timeout_s = spin_feedback_timeout_s_;
    context_->spin_region_wait_sec = spin_region_wait_sec_;
    context_->autoaim_engaged_timeout_s = autoaim_engaged_timeout_s_;
    context_->setSpinModeRequest(context_->spin_normal_mode);

    std::string error;
    if (!context_->regions.load(region_file_, error)) {
      throw std::runtime_error(error);
    }
    if (!loadWaypointsCsv(waypoint_file_, default_wait_sec_, context_->waypoints, error)) {
      throw std::runtime_error(error);
    }

    RCLCPP_INFO(
      get_logger(), "已加载 %zu 个区域, %zu 个航点: %s / %s",
      context_->regions.regions().size(), context_->waypoints.size(),
      region_file_.c_str(), waypoint_file_.c_str());

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);

    referee_sub_ = create_subscription<RefereeState>(
      referee_topic_, 10,
      [this](const RefereeState::SharedPtr msg) {
        context_->setReferee(
          msg->hp, msg->zone_status, msg->is_defence, msg->is_attack);
      });
    goal_blocked_sub_ = create_subscription<std_msgs::msg::Bool>(
      goal_blocked_topic_, 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        context_->setGoalBlocked(msg->data);
      });
    spin_feedback_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      spin_feedback_topic_, 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (spin_feedback_index_ < 0 ||
          spin_feedback_index_ >= static_cast<int>(msg->data.size()))
        {
          return;
        }
        const double value = msg->data[static_cast<std::size_t>(spin_feedback_index_)];
        if (std::isfinite(value)) {
          context_->setSpinObservation(value);
        }
      });
    spin_motion_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      spin_motion_topic_, 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        if (std::isfinite(msg->angular.z)) {
          context_->setSerialMotionWz(msg->angular.z);
        }
      });
    autoaim_engaged_sub_ = create_subscription<std_msgs::msg::Bool>(
      autoaim_engaged_topic_, 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data != last_autoaim_engaged_) {
          RCLCPP_INFO(
            get_logger(), "自瞄目标准入 -> %s", msg->data ? "true" : "false");
          last_autoaim_engaged_ = msg->data;
        }
        context_->setAutoaimEngaged(msg->data);
      });

    state_pub_ = create_publisher<std_msgs::msg::String>("/decision/state", 10);
    spin_mode_pub_ = create_publisher<std_msgs::msg::UInt8>(spin_mode_topic_, 10);
    region_pub_ = create_publisher<std_msgs::msg::String>(
      "/decision/current_region", 10);
    blocked_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/decision/goal_blocked", 10);
    autoaim_enable_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/decision/autoaim_enable", 10);

    status_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&SentryDecisionNode::publishStatus, this));
  }

  void loadTree()
  {
    BT::BehaviorTreeFactory factory;
    registerDecisionNodes(factory, context_, nav_client_);
    try {
      tree_ = std::make_unique<BT::Tree>(factory.createTreeFromFile(bt_xml_));
    } catch (const std::exception & e) {
      throw std::runtime_error("failed to load behavior tree '" + bt_xml_ + "': " + e.what());
    }
    tree_->rootBlackboard()->set<int>("wp_idx", 0);

    if (groot_port_ > 0) {
      try {
        groot_publisher_ = std::make_unique<BT::Groot2Publisher>(
          *tree_, static_cast<unsigned>(groot_port_));
        RCLCPP_INFO(
          get_logger(),
          "Groot2Publisher 已启动: server=tcp://*:%d publisher=tcp://*:%d",
          groot_port_, groot_port_ + 1);
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          get_logger(), "Groot2Publisher 启动失败 (port=%d): %s，继续无 Groot2 运行",
          groot_port_, e.what());
      }
    } else {
      RCLCPP_INFO(get_logger(), "Groot2Publisher 已禁用 (groot_port<=0)");
    }
    RCLCPP_INFO(get_logger(), "行为树已加载: %s", bt_xml_.c_str());
  }

  void tick()
  {
    if (tree_) {
      tree_->tickOnce();
    }
  }

  double tickHz() const
  {
    return std::max(1.0, tick_hz_);
  }

private:
  void publishStatus()
  {
    std::string region = "UNKNOWN";
    try {
      const auto tf = tf_buffer_->lookupTransform(
        map_frame_, robot_base_frame_, tf2::TimePointZero);
      const auto & translation = tf.transform.translation;
      const std::string current = context_->regions.regionAt(translation.x, translation.y);
      region = current.empty() ? "OUTSIDE" : current;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "等待 TF %s -> %s 以判断当前区域: %s",
        map_frame_.c_str(), robot_base_frame_.c_str(), e.what());
    }

    const std::string state = context_->decisionState();
    const bool blocked = context_->goalBlocked();

    std_msgs::msg::String state_msg;
    state_msg.data = state;
    state_pub_->publish(state_msg);

    std_msgs::msg::String region_msg;
    region_msg.data = region;
    region_pub_->publish(region_msg);

    std_msgs::msg::Bool blocked_msg;
    blocked_msg.data = blocked;
    blocked_pub_->publish(blocked_msg);

    std_msgs::msg::Bool autoaim_enable_msg;
    autoaim_enable_msg.data = context_->autoaimEnabled();
    autoaim_enable_pub_->publish(autoaim_enable_msg);

    const uint8_t spin_mode = context_->spinModeRequest();
    std_msgs::msg::UInt8 spin_mode_msg;
    spin_mode_msg.data = spin_mode;
    spin_mode_pub_->publish(spin_mode_msg);

    if (spin_mode != last_spin_mode_) {
      RCLCPP_INFO(
        get_logger(), "小陀螺请求模式 -> %u", static_cast<unsigned>(spin_mode));
      last_spin_mode_ = spin_mode;
    }

    if (state != last_state_ || region != last_region_ || blocked != last_blocked_) {
      RCLCPP_INFO(
        get_logger(), "决策状态: state=%s region=%s goal_blocked=%s",
        state.c_str(), region.c_str(), blocked ? "true" : "false");
      last_state_ = state;
      last_region_ = region;
      last_blocked_ = blocked;
    }
  }

  std::string region_file_;
  std::string waypoint_file_;
  std::string bt_xml_;
  std::string referee_topic_;
  std::string goal_blocked_topic_;
  std::string map_frame_;
  std::string robot_base_frame_;
  double default_wait_sec_{2.0};
  bool require_referee_{true};
  int groot_port_{5555};
  double tick_hz_{20.0};
  std::string spin_mode_topic_;
  std::string spin_feedback_topic_;
  std::string spin_motion_topic_;
  int spin_feedback_index_{1};
  std::string spin_region_;
  int spin_normal_mode_{2};
  int spin_high_mode_{4};
  double spin_down_threshold_rad_s_{3.4};
  double spin_down_hold_s_{0.25};
  double spin_feedback_timeout_s_{0.6};
  double spin_region_wait_sec_{5.0};
  std::string autoaim_engaged_topic_;
  double autoaim_engaged_timeout_s_{0.6};

  std::shared_ptr<DecisionContext> context_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<RefereeState>::SharedPtr referee_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr goal_blocked_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr spin_feedback_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr spin_motion_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr autoaim_engaged_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr spin_mode_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr region_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr blocked_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr autoaim_enable_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::unique_ptr<BT::Tree> tree_;
  std::unique_ptr<BT::Groot2Publisher> groot_publisher_;

  std::string last_state_;
  std::string last_region_;
  bool last_blocked_{false};
  bool last_autoaim_engaged_{false};
  uint8_t last_spin_mode_{2};
};

}  // namespace sentry_decision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<sentry_decision::SentryDecisionNode>();
    node->loadTree();

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / node->tickHz()));

    while (rclcpp::ok()) {
      executor.spin_some(std::chrono::milliseconds(1));
      try {
        node->tick();
      } catch (const std::exception & e) {
        RCLCPP_ERROR(node->get_logger(), "行为树 tick 异常: %s", e.what());
      }
      std::this_thread::sleep_for(period);
    }
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("sentry_decision"), "启动失败: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
}
