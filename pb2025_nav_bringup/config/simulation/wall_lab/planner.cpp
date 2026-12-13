#include <nav2_mppi_controller/optimizer.hpp>
#include <cstring>
#include <iostream>

// No ROS command publisher. MPPI returns a velocity vector directly.
struct Planner {
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map;
  std::unique_ptr<mppi::ParametersHandler> handler;
  mppi::Optimizer opt;
  explicit Planner(const char *yaml) {
    const char *args[] = {"wall_lab", "--ros-args", "--params-file", yaml};
    rclcpp::init(4, args);
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wall_mppi");
    map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("wall_grid");
    map->set_parameter(rclcpp::Parameter("robot_radius", 0.40));
    map->on_configure(rclcpp_lifecycle::State());
    handler = std::make_unique<mppi::ParametersHandler>(node);
    opt.initialize(node, "FollowPath", map, handler.get());
  }
  ~Planner() { map->on_cleanup(rclcpp_lifecycle::State()); }
};

extern "C" Planner *planner_open(const char *file) { return new Planner(file); }
extern "C" void planner_close(Planner *p) { delete p; rclcpp::shutdown(); }
extern "C" int plan_step(Planner *p, double *state, double *path, int n,
                         unsigned char *grid, double *cmd) {
  auto cm = p->map->getCostmap();
  cm->resizeMap(100, 100, .05, state[4]-2.5, state[5]-2.5);
  std::memcpy(cm->getCharMap(), grid, 10000);
  geometry_msgs::msg::PoseStamped robot;
  robot.header.frame_id = "map";
  robot.header.stamp = p->node->now();
  robot.pose.orientation.w = 1.;
  robot.pose.position.x = state[0]; robot.pose.position.y = state[1];
  geometry_msgs::msg::Twist speed;
  speed.linear.x = state[2]; speed.linear.y = state[3];
  nav_msgs::msg::Path plan;
  plan.header = robot.header;
  for (int i=0; i<n; ++i) {
    auto pt = robot;
    pt.pose.position.x = path[i*2]; pt.pose.position.y = path[i*2+1];
    plan.poses.push_back(pt);
  }
  try {
    auto v = p->opt.evalControl(robot, speed, plan, nullptr).twist;
    cmd[0] = v.linear.x; cmd[1] = v.linear.y;
    return 1;
  } catch (std::exception &e) {
    std::cerr << e.what() << std::endl;
    return 0;
  }
}
