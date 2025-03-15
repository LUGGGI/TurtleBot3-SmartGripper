#include <string>
#include <memory>
#include <fstream>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/point.hpp>
#include "turtlebot_interfaces/srv/nav_command.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "behaviortree_ros2/bt_service_node.hpp"
#include "behaviortree_ros2/plugins.hpp"

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"


using namespace turtlebot_interfaces::srv;

class NavCmdSetInitPosition : public BT::RosServiceNode<NavCommand>
{
  public:
    NavCmdSetInitPosition(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosServiceNode<NavCommand>(name, config, params)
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

    bool setRequest(Request::SharedPtr& request) override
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
      request->command = "set_initial_pose";
      request->pose = pose;

      return true;
    }

    BT::NodeStatus onResponseReceived(const Response::SharedPtr& response) override
    {
      RCLCPP_INFO(logger(), "Response received: %s", response->message.c_str());
      if (response != nullptr) {
        if (response->result == true) {
          RCLCPP_INFO(logger(), "Initial position set");
          return BT::NodeStatus::SUCCESS;
        }
      }
      RCLCPP_ERROR(logger(), "Failed to set initial position");
      return BT::NodeStatus::FAILURE;
    }
};


class NavCmdGoToPose : public BT::RosServiceNode<NavCommand>
{
  public:
    NavCmdGoToPose(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosServiceNode<NavCommand>(name, config, params)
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

    bool setRequest(Request::SharedPtr& request) override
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
      request->command = "go_to_pose";
      request->pose = pose;

      return true;
    }

    BT::NodeStatus onResponseReceived(const Response::SharedPtr& response) override
    {
      if (response != nullptr) {
        if (response->result == true) {
          RCLCPP_INFO(logger(), "Go to pose successful");
          return BT::NodeStatus::SUCCESS;
        }
        RCLCPP_ERROR(logger(), "Error with go to pose command: %s", response->message.c_str());
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_ERROR(logger(), "Empty response received");
        return BT::NodeStatus::FAILURE;
    }
};

// create plugins that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<NavCmdSetInitPosition>("NavCmdSetInitPosition", params);
  factory.registerNodeType<NavCmdGoToPose>("NavCmdGoToPose", params);
}


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;

  auto navigation_ctrl_node = rclcpp::Node::make_shared("NavigationCtrl");
  BT::RosNodeParams params(navigation_ctrl_node);
  params.server_timeout = std::chrono::seconds(60);
  params.wait_for_server_timeout = std::chrono::seconds(10);
  factory.registerNodeType<NavCmdSetInitPosition>("NavCmdSetInitPosition", params);
  factory.registerNodeType<NavCmdGoToPose>("NavCmdGoToPose", params);

  // create TreeNode model for Groot and save to file
  std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/navigation_ctrl/src/bt_navigation_ctrl_models.xml");
  file << BT::writeTreeNodesModelXML(factory);
  file.close();

  auto tree = factory.createTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/navigation_ctrl_tree.xml");

  tree.tickWhileRunning();


  return 0;
}
