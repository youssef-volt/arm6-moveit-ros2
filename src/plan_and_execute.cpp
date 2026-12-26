// Plan to a pose with MoveIt 2, execute it on the mock system, and measure where the arm ended up.
//
// The target is built from the "ready" named state through the forward kinematics in
// include/arm6_moveit/fk.hpp, offset by a parameterised amount, so the pose asked for is reachable by
// construction and the error printed at the end is a real measurement of where the joints went rather
// than a comparison of the planner against itself.
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "arm6_moveit/fk.hpp"

namespace
{
std::string format_result(double position_error_m, double orientation_error_rad, std::size_t points)
{
  char buffer[256];
  std::snprintf(buffer, sizeof(buffer),
                "RESULT position_error_mm=%.3f orientation_error_deg=%.3f trajectory_points=%zu",
                position_error_m * 1000.0, orientation_error_rad * 180.0 / M_PI, points);
  return std::string(buffer);
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "plan_and_execute",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  const double offset_x = node->get_parameter_or("target_offset_x", 0.05);
  const double offset_z = node->get_parameter_or("target_offset_z", -0.03);
  const double planning_time = node->get_parameter_or("planning_time", 5.0);
  const double tolerance_mm = node->get_parameter_or("tolerance_mm", 5.0);
  const double tolerance_deg = node->get_parameter_or("tolerance_deg", 2.0);
  const std::string group = node->get_parameter_or("group", std::string("arm"));

  auto publisher = node->create_publisher<std_msgs::msg::String>("~/result", rclcpp::QoS(1).transient_local());

  // the node has to be spun for the current-state monitor to see joint_states at all: without this the
  // first thing the node reported was "no current state: the joint state broadcaster is not publishing",
  // which was true of the node and not of the broadcaster
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});
  // every exit from here on stops the spinner before shutting down: a joinable thread that is destroyed
  // without a join terminates the process, which would turn a clean failure into a crash
  const auto finish = [&executor, &spinner](int code) {
      executor.cancel();
      if (spinner.joinable()) {
        spinner.join();
      }
      rclcpp::shutdown();
      return code;
    };

  moveit::planning_interface::MoveGroupInterface move_group(node, group);
  move_group.setPlanningTime(planning_time);
  move_group.setMaxVelocityScalingFactor(0.4);
  move_group.setMaxAccelerationScalingFactor(0.4);

  // the current state has to be there before a plan means anything: the joint state broadcaster is
  // what publishes it, and the launch file starts it before this node
  moveit::core::RobotStatePtr current = move_group.getCurrentState(10.0);
  if (!current) {
    RCLCPP_ERROR(node->get_logger(), "no current state: the joint state broadcaster is not publishing");
    return finish(1);
  }
  if (!move_group.setNamedTarget("ready")) {
    RCLCPP_ERROR(node->get_logger(), "the group has no named state called ready");
    return finish(1);
  }
  move_group.move();  // start from ready, so the run is the same every time
  // the mock system arrives instantly but the controller still has a trajectory to finish; planning
  // against a state that is a moment out of date is what made execution fail with -4,
  // MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  move_group.setStartStateToCurrentState();

  // the pose to ask for: where the tool is at "ready", moved by the offsets, same orientation
  const std::array<double, 6> ready_q = {0.4, -0.6, 0.9, 0.2, 0.5, -0.3};
  const arm6_moveit::Mat4 ready_tool = arm6_moveit::forward(ready_q);
  const auto ready_position = ready_tool.translation();

  geometry_msgs::msg::PoseStamped target;
  target.header.frame_id = move_group.getPlanningFrame();
  target.pose.position.x = ready_position[0] + offset_x;
  target.pose.position.y = ready_position[1];
  target.pose.position.z = ready_position[2] + offset_z;
  target.pose.orientation.w = 1.0;   // the arm at ready has its tool frame axis-aligned
  move_group.setPoseTarget(target);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const auto planned = move_group.plan(plan);
  if (planned != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "planning failed with code %d", planned.val);
    return finish(1);
  }
  const std::size_t points = plan.trajectory.joint_trajectory.points.size();

  const auto executed = move_group.execute(plan);
  if (executed != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "execution failed with code %d", executed.val);
    return finish(1);
  }

  // where the joints actually are, through the model that does not depend on the planner
  const std::vector<double> reached = move_group.getCurrentJointValues();
  std::array<double, 6> reached_q{};
  for (std::size_t i = 0; i < reached_q.size() && i < reached.size(); ++i) {
    reached_q[i] = reached[i];
  }
  const arm6_moveit::Mat4 reached_tool = arm6_moveit::forward(reached_q);
  const auto reached_position = reached_tool.translation();

  double squared = 0.0;
  for (int i = 0; i < 3; ++i) {
    const double d = reached_position[i] - ready_position[i] - (i == 0 ? offset_x : (i == 2 ? offset_z : 0.0));
    squared += d * d;
  }
  const double position_error_m = std::sqrt(squared);

  arm6_moveit::Mat4 target_tool = arm6_moveit::Mat4::identity();
  target_tool.m[0][3] = target.pose.position.x;
  target_tool.m[1][3] = target.pose.position.y;
  target_tool.m[2][3] = target.pose.position.z;
  const double orientation_error_rad = arm6_moveit::orientation_error(reached_tool, target_tool);

  const std::string result = format_result(position_error_m, orientation_error_rad, points);
  std_msgs::msg::String message;
  message.data = result;
  publisher->publish(message);
  RCLCPP_INFO(node->get_logger(), "%s", result.c_str());

  const bool within = position_error_m * 1000.0 <= tolerance_mm &&
    orientation_error_rad * 180.0 / M_PI <= tolerance_deg;
  if (!within) {
    RCLCPP_ERROR(node->get_logger(), "the arm did not reach the pose: outside %.1f mm or %.1f deg",
                 tolerance_mm, tolerance_deg);
  }
  return finish(within ? 0 : 2);
}
