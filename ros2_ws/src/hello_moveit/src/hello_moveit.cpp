#include <memory>
#include <iostream>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

int main(int argc, char * argv[])
{
  // Initialize ROS and create the Node
  rclcpp::init(argc, argv);
  auto const node = std::make_shared<rclcpp::Node>(
    "hello_moveit",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  );

  // Create a ROS logger
  auto const logger = rclcpp::get_logger("hello_moveit");

  // Next step goes here
  // Create the MoveIt MoveGroup Interface
  using moveit::planning_interface::MoveGroupInterface;
  auto move_group_interface = MoveGroupInterface(node, "arm");

  // Get current state
  // auto const current_state = move_group_interface.getCurrentState(5.0);

  // // Now, let's modify one of the joints, plan to the new joint space goal, and visualize the plan.
  // joint_group_positions[0] = -1.0;  // radians
  // bool within_bounds = move_group.setJointValueTarget(joint_group_positions);
  // if (!within_bounds)
  // {
  //   RCLCPP_WARN(logger, "Target joint position(s) were outside of limits, but we will plan and clamp to the limits ");
  // }

  // // Now, we call the planner to compute the plan and visualize it.
  // moveit::planning_interface::MoveGroupInterface::Plan my_plan;
  // bool success = (move_group.plan(my_plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);

  // RCLCPP_INFO(logger, "Visualizing plan 1 (joint space goal) %s", success ? "" : "FAILED");

  // // execute the plan
  // if (success)
  // {
  //   move_group.execute(my_plan);
  // }

  // std::vector<double> joint_group_positions;
  // current_state->copyJointGroupPositions(joint_model_group, joint_group_positions);


  auto current_pose = move_group_interface.getCurrentPose().pose;
  RCLCPP_INFO(logger, "Current Pose: %f %f %f",
    current_pose.position.x,
    current_pose.position.y,
    current_pose.position.z
  );

  // auto target_pose = current_pose;

  // target_pose.position.x += 0.01;

  

  // Grip pose
  auto const target_pose = []{
    geometry_msgs::msg::Pose msg;
    msg.orientation.w = 0.733;
    msg.orientation.x = 0.0;
    msg.orientation.y = 0.68;
    msg.orientation.z = 0.0;
    msg.position.x = 0.166;
    msg.position.y = -0.0;
    msg.position.z = 0.049;
    return msg;
  }();
  move_group_interface.setPoseTarget(target_pose);

  // Create a plan to that target pose
  auto const [success, plan] = [&move_group_interface]{
    moveit::planning_interface::MoveGroupInterface::Plan msg;
    auto const ok = static_cast<bool>(move_group_interface.plan(msg));
    return std::make_pair(ok, msg);
  }();

  // Execute the plan
  if(success) {
    move_group_interface.execute(plan);
  } else {
    RCLCPP_ERROR(logger, "Planing failed!");
  }
  
  // wait for 5 seconds
  rclcpp::sleep_for(std::chrono::seconds(5));
  

  // Initial pose
  auto const target_pose_2 = []{
    geometry_msgs::msg::Pose msg;
    msg.orientation.w = 1.0;
    msg.orientation.x = 0.0;
    msg.orientation.y = 0.016;
    msg.orientation.z = 0.0;
    msg.position.x = 0.082;
    msg.position.y = -0.0;
    msg.position.z = 0.29;
    return msg;
  }();
  
  move_group_interface.setPoseTarget(target_pose_2);

  // Create a plan to that target pose
  auto const [success2, plan2] = [&move_group_interface]{
    moveit::planning_interface::MoveGroupInterface::Plan msg2;
    auto const ok2 = static_cast<bool>(move_group_interface.plan(msg2));
    return std::make_pair(ok2, msg2);
  }();

  // Execute the plan
  if(success2) {
    move_group_interface.execute(plan2);
  } else {
    RCLCPP_ERROR(logger, "Planing failed!");
  }

  // Shutdown ROS
  rclcpp::shutdown();
  return 0;
}
