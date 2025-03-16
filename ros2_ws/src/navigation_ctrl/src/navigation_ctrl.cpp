#include <string>
#include <memory>
#include <fstream>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav2_msgs/action/drive_on_heading.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include "turtlebot_interfaces/action/nav_set_init_pose.hpp"
#include "turtlebot_interfaces/action/nav_go_to_pose.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "behaviortree_ros2/bt_action_node.hpp"
#include "behaviortree_ros2/plugins.hpp"

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"


using namespace turtlebot_interfaces::action;

class NavCmdSetInitPosition : public BT::RosActionNode<NavSetInitPose>
{
  public:
    NavCmdSetInitPosition(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosActionNode<NavSetInitPose>(name, config, params)
    {
    }

    static BT::PortsList providedPorts()
    {
      return providedBasicPorts({
        BT::InputPort<double>("x", "The x position of the initial pose"),
        BT::InputPort<double>("y", "The y position of the initial pose"),
        BT::InputPort<double>("theta", "The orientation of the initial pose")
      });
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      // get the x, y, and theta values from the input ports
      auto x = getInput<double>("x");
      if (!x){
        throw BT::RuntimeError("missing required input [x]: ", x.error());
      }
      auto y = getInput<double>("y");
      if (!y){
        throw BT::RuntimeError("missing required input [y]: ", y.error());
      }
      auto theta = getInput<double>("theta");
      if (!theta){
        throw BT::RuntimeError("missing required input [theta]: ", theta.error());
      }

      
      // create Pose message
      geometry_msgs::msg::Pose pose;
      pose.position.x = x.value();
      pose.position.y = y.value();
      // get the quaternion from theta
      tf2::Quaternion quaternion;
      quaternion.setRPY(0, 0, theta.value() * M_PI / 180);
      pose.orientation = tf2::toMsg(quaternion);
      
      RCLCPP_INFO(logger(), "Setting initial position: %.2f, %.2f, %.2f; q: (%.2f, %.2f, %.2f, %.2f)", x.value(), y.value(), theta.value(), pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);

      // set the the request
      goal.pose = pose;

      return true;
    }

    BT::NodeStatus onResultReceived(const WrappedResult& wr) override
    {
      if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_ERROR(logger(), "Failed to set initial position: %s", wr.result->result_msg.c_str());
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO(logger(), "Initial position set: %s", wr.result->result_msg.c_str());
      return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override
    {
      RCLCPP_INFO(logger(), "Feedback: %s", feedback->feedback_msg.c_str());
      return BT::NodeStatus::RUNNING;
    }
};


class NavCmdGoToPose : public BT::RosActionNode<NavGoToPose>
{
  public:
    NavCmdGoToPose(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosActionNode<NavGoToPose>(name, config, params)
    {
    }

    static BT::PortsList providedPorts()
    {
      return providedBasicPorts({
        BT::InputPort<double>("x", "The x position of the goal pose"),
        BT::InputPort<double>("y", "The y position of the goal pose"),
        BT::InputPort<double>("theta", "The orientation of the goal pose")
      });
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      // get the x, y, and theta values from the input ports
      auto x = getInput<double>("x");
      if (!x){
        throw BT::RuntimeError("missing required input [x]: ", x.error());
      }
      auto y = getInput<double>("y");
      if (!y){
        throw BT::RuntimeError("missing required input [y]: ", y.error());
      }
      auto theta = getInput<double>("theta");
      if (!theta){
        throw BT::RuntimeError("missing required input [theta]: ", theta.error());
      }
      
      // create Pose message
      geometry_msgs::msg::Pose pose;
      pose.position.x = x.value();
      pose.position.y = y.value();
      // get the quaternion from theta
      tf2::Quaternion quaternion;
      quaternion.setRPY(0, 0, theta.value() * M_PI / 180);
      pose.orientation = tf2::toMsg(quaternion);
      
      RCLCPP_INFO(logger(), "Go to pose: %.2f, %.2f, %.2f; q: (%.2f, %.2f, %.2f, %.2f)", x.value(), y.value(), theta.value(), pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);

      // set the the request
      goal.pose = pose;

      return true;
    }

    BT::NodeStatus onResultReceived(const WrappedResult& wr) override
    {
      if (wr.code == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_WARN(logger(), "Go to pose canceled: %s", wr.result->result_msg.c_str());
        return BT::NodeStatus::FAILURE;
      }
      if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_ERROR(logger(), "Failed to go to pose: %s", wr.result->result_msg.c_str());
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO(logger(), "Go to pose successful: %s", wr.result->result_msg.c_str());
      return BT::NodeStatus::SUCCESS;
    }
    
    BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override
    {
      RCLCPP_INFO(logger(), "Feedback: %s", feedback->feedback_msg.c_str());
      return BT::NodeStatus::RUNNING;
    }
};

class NavCmdDriveOnHeading : public BT::RosActionNode<nav2_msgs::action::DriveOnHeading>
{
  public:
    NavCmdDriveOnHeading(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosActionNode<nav2_msgs::action::DriveOnHeading>(name, config, params)
    {
    }

    static BT::PortsList providedPorts()
    {
      return providedBasicPorts({
        BT::InputPort<float>("distance", "The distance to drive to in m"),
        BT::InputPort<float>("speed", "The speed to drive at"),
        BT::InputPort<int>("time_allowance", "The time allowed to reach the goal in seconds")
      });
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      // get the heading and speed values from the input ports
      auto distance = getInput<float>("distance");
      if (!distance){
        throw BT::RuntimeError("missing required input [distance]: ", distance.error());
      }
      auto speed = getInput<float>("speed");
      if (!speed){
        throw BT::RuntimeError("missing required input [speed]: ", speed.error());
      }
      auto time_allowance = getInput<int>("time_allowance");
      if (!time_allowance){
        throw BT::RuntimeError("missing required input [time_allowance]: ", time_allowance.error());
      }

      RCLCPP_INFO(logger(), "Drive %.2f m on heading at %.2f m/s", distance.value(), speed.value());
      
      // set the the request
      goal.target = geometry_msgs::msg::Point();
      goal.target.x = distance.value();
      goal.speed = speed.value();
      goal.time_allowance = builtin_interfaces::msg::Duration();
      goal.time_allowance.sec = time_allowance.value();
      return true;
    }

    BT::NodeStatus onResultReceived(const WrappedResult& wr) override
    {
      if (wr.code == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_WARN(logger(), "Drive on heading canceled after %d s", wr.result->total_elapsed_time.sec);
        return BT::NodeStatus::FAILURE;
      }
      if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_ERROR(logger(), "Failed to drive on heading after %d s", wr.result->total_elapsed_time.sec);
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO(logger(), "Drive on heading successful after %d s", wr.result->total_elapsed_time.sec);
      return BT::NodeStatus::SUCCESS;
    }
    
    BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override
    {
      RCLCPP_INFO(logger(), "Feedback: distance traveled: %f m", feedback->distance_traveled);
      return BT::NodeStatus::RUNNING;
    }
};


class NavCmdBackUp : public BT::RosActionNode<nav2_msgs::action::BackUp>
{
  public:
    NavCmdBackUp(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosActionNode<nav2_msgs::action::BackUp>(name, config, params)
    {
    }

    static BT::PortsList providedPorts()
    {
      return providedBasicPorts({
        BT::InputPort<float>("distance", "The distance to back up in m"),
        BT::InputPort<float>("speed", "The speed to back up at"),
        BT::InputPort<int>("time_allowance", "The time allowed to reach the goal in seconds")
      });
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      // get the heading and speed values from the input ports
      auto distance = getInput<float>("distance");
      if (!distance){
        throw BT::RuntimeError("missing required input [distance]: ", distance.error());
      }
      auto speed = getInput<float>("speed");
      if (!speed){
        throw BT::RuntimeError("missing required input [speed]: ", speed.error());
      }
      auto time_allowance = getInput<int>("time_allowance");
      if (!time_allowance){
        throw BT::RuntimeError("missing required input [time_allowance]: ", time_allowance.error());
      }

      RCLCPP_INFO(logger(), "Back up %.2f m at %.2f m/s", distance.value(), speed.value());
      
      // set the the request
      goal.target = geometry_msgs::msg::Point();
      goal.target.x = distance.value();
      goal.speed = speed.value();
      goal.time_allowance = builtin_interfaces::msg::Duration();
      goal.time_allowance.sec = time_allowance.value();
      return true;
    }

    BT::NodeStatus onResultReceived(const WrappedResult& wr) override
    {
      if (wr.code == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_WARN(logger(), "Back up canceled after %d s", wr.result->total_elapsed_time.sec);
        return BT::NodeStatus::FAILURE;
      }
      if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_ERROR(logger(), "Failed to back up after %d s", wr.result->total_elapsed_time
.sec);
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO(logger(), "Back up successful after %d s", wr.result->total_elapsed_time.sec);
      return BT::NodeStatus::SUCCESS;
    }
    
    BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override
    {
      RCLCPP_INFO(logger(), "Feedback: distance traveled: %f m", feedback->distance_traveled);
      return BT::NodeStatus::RUNNING;
    }
};


class NavSpin : public BT::RosActionNode<nav2_msgs::action::Spin>
{
  public:
    NavSpin(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosActionNode<nav2_msgs::action::Spin>(name, config, params)
    {
    }

    static BT::PortsList providedPorts()
    {
      return providedBasicPorts({
        BT::InputPort<float>("target_yaw", "The angular distance to spin in degrees"),
        BT::InputPort<int>("time_allowance", "The time allowed to reach the goal in seconds")
      });
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      // get the heading and speed values from the input ports
      auto target_yaw = getInput<float>("target_yaw");
      if (!target_yaw){
        throw BT::RuntimeError("missing required input [target_yaw]: ", target_yaw.error());
      }
      auto time_allowance = getInput<int>("time_allowance");
      if (!time_allowance){
        throw BT::RuntimeError("missing required input [time_allowance]: ", time_allowance.error());
      }

      RCLCPP_INFO(logger(), "Spin %.2f degrees", target_yaw.value());
      
      // set the the request
      goal.target_yaw = target_yaw.value() * M_PI / 180;
      goal.time_allowance = builtin_interfaces::msg::Duration();
      goal.time_allowance.sec = time_allowance.value();
      return true;
    }

    BT::NodeStatus onResultReceived(const WrappedResult& wr) override
    {
      if (wr.code == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_WARN(logger(), "Spin canceled after %d s", wr.result->total_elapsed_time.sec);
        return BT::NodeStatus::FAILURE;
      }
      if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_ERROR(logger(), "Failed to spin after %d s", wr.result->total_elapsed_time.sec);
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO(logger(), "Spin successful after %d s", wr.result->total_elapsed_time.sec);
      return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override
    {
      RCLCPP_INFO(logger(), "Feedback: yaw rotated: %f degrees", feedback->angular_distance_traveled * 180 / M_PI);
      return BT::NodeStatus::RUNNING;
    }
};


// create plugins that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<NavCmdSetInitPosition>("NavCmdSetInitPosition", params);
  factory.registerNodeType<NavCmdGoToPose>("NavCmdGoToPose", params);
  factory.registerNodeType<NavCmdDriveOnHeading>("NavCmdDriveOnHeading", params);
  factory.registerNodeType<NavCmdBackUp>("NavCmdBackUp", params);
  factory.registerNodeType<NavSpin>("NavSpin", params);
}


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;

  auto navigation_ctrl_node = rclcpp::Node::make_shared("NavigationCtrl");
  BT::RosNodeParams params(navigation_ctrl_node);
  // params.server_timeout = std::chrono::seconds(60);
  // params.wait_for_server_timeout = std::chrono::seconds(10);
  factory.registerNodeType<NavCmdSetInitPosition>("NavCmdSetInitPosition", params);
  factory.registerNodeType<NavCmdGoToPose>("NavCmdGoToPose", params);
  factory.registerNodeType<NavCmdDriveOnHeading>("NavCmdDriveOnHeading", params);
  factory.registerNodeType<NavCmdBackUp>("NavCmdBackUp", params);
  factory.registerNodeType<NavSpin>("NavSpin", params);

  // create TreeNode model for Groot and save to file
  std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/navigation_ctrl/src/bt_navigation_ctrl_models.xml");
  file << BT::writeTreeNodesModelXML(factory);
  file.close();

  auto tree = factory.createTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/navigation_ctrl_tree.xml");

  tree.tickWhileRunning();


  return 0;
}
