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

template <typename T>
class NavCmdBaseClass: public BT::RosActionNode<T>
{
  public:
    NavCmdBaseClass(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params, std::string action_name)
      : BT::RosActionNode<T>(name, config, [&params, &action_name] { 
        BT::RosNodeParams updated_params = params;
        // using lambda expression to set the action server name
        updated_params.default_port_value = action_name;
        return updated_params; 
      }())
    {
    }
};


class NavCmdSetInitPosition : public NavCmdBaseClass<NavSetInitPose>
{
  public:
    NavCmdSetInitPosition(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : NavCmdBaseClass<NavSetInitPose>(name, config, params, "nav_set_init_pose")
    {
    }

    static BT::PortsList providedPorts()
    {
      return{
        BT::InputPort<double>("orientation", "The orientation of the initial pose in degrees"),
        BT::InputPort<double>("y", "The y position of the initial pose"),
        BT::InputPort<double>("x", "The x position of the initial pose")
      };
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      double orientation;
      getInput("x", goal.pose.position.x);
      getInput("y", goal.pose.position.y);
      getInput("orientation", orientation);

      // get the quaternion from orientation
      tf2::Quaternion quaternion;
      quaternion.setRPY(0, 0, orientation * M_PI / 180);
      goal.pose.orientation = tf2::toMsg(quaternion);
      
      RCLCPP_INFO(logger(), "Setting initial position: %.2f, %.2f, %.2f; q: (%.2f, %.2f, %.2f, %.2f)", goal.pose.position.x, goal.pose.position.y, orientation, goal.pose.orientation.x, goal.pose.orientation.y, goal.pose.orientation.z, goal.pose.orientation.w);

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


class NavCmdGoToPose : public NavCmdBaseClass<NavGoToPose>
{
  public:
    NavCmdGoToPose(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : NavCmdBaseClass<NavGoToPose>(name, config, params, "nav_go_to_pose")
    {
    }

    static BT::PortsList providedPorts()
    {
      return{
        BT::InputPort<double>("orientation", "The orientation of the initial pose in degrees"),
        BT::InputPort<double>("y", "The y position of the initial pose"),
        BT::InputPort<double>("x", "The x position of the initial pose")
      };
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      double orientation;
      getInput("x", goal.pose.position.x);
      getInput("y", goal.pose.position.y);
      getInput("orientation", orientation);

      // get the quaternion from orientation
      tf2::Quaternion quaternion;
      quaternion.setRPY(0, 0, orientation * M_PI / 180);
      goal.pose.orientation = tf2::toMsg(quaternion);
      
      RCLCPP_INFO(logger(), "Go to pose %.2f, %.2f, %.2f; q: (%.2f, %.2f, %.2f, %.2f)", goal.pose.position.x, goal.pose.position.y, orientation, goal.pose.orientation.x, goal.pose.orientation.y, goal.pose.orientation.z, goal.pose.orientation.w);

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


class NavCmdDriveOnHeading : public NavCmdBaseClass<nav2_msgs::action::DriveOnHeading>
{
  public:
    NavCmdDriveOnHeading(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : NavCmdBaseClass<nav2_msgs::action::DriveOnHeading>(name, config, params, "drive_on_heading")
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::InputPort<int>("time_allowance", 10, "The time allowed to reach the goal in seconds"),
        BT::InputPort<double>("speed", "The speed to drive at"),
        BT::InputPort<double>("distance", "The distance to drive to in m")
      };
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      // get the heading and speed values from the input ports
      getInput("distance", goal.target.x);
      getInput("speed", goal.speed);
      getInput("time_allowance", goal.time_allowance.sec);

      RCLCPP_INFO(logger(), "Drive %.2f m on heading at %.2f m/s", goal.target.x, goal.speed);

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


class NavCmdBackUp : public NavCmdBaseClass<nav2_msgs::action::BackUp>
{
  public:
    NavCmdBackUp(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : NavCmdBaseClass<nav2_msgs::action::BackUp>(name, config, params, "backup")
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::InputPort<int>("time_allowance", 10, "The time allowed to reach the goal in seconds"),
        BT::InputPort<double>("speed", "The speed to back up at"),
        BT::InputPort<double>("distance", "The distance to back up in m")
      };
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      // get the heading and speed values from the input ports
      getInput("distance", goal.target.x);
      getInput("speed", goal.speed);
      getInput("time_allowance", goal.time_allowance.sec);

      RCLCPP_INFO(logger(), "Back up %.2f m on heading at %.2f m/s", goal.target.x, goal.speed);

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


class NavCmdSpin : public NavCmdBaseClass<nav2_msgs::action::Spin>
{
  public:
    NavCmdSpin(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : NavCmdBaseClass<nav2_msgs::action::Spin>(name, config, params, "spin")
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::InputPort<int>("time_allowance", 10, "The time allowed to reach the goal in seconds"),
        BT::InputPort<double>("target_yaw", "The angular distance to spin in degrees")
      };
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      // get the target yaw and time allowance values from the input ports
      getInput("target_yaw", goal.target_yaw);
      getInput("time_allowance", goal.time_allowance.sec);

      RCLCPP_INFO(logger(), "Spin %.2f degrees", goal.target_yaw);
      goal.target_yaw *= M_PI / 180;  // convert to radians
      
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


class NavCmdGetMoveToPoint : public BT::SyncActionNode
{
  public:
    NavCmdGetMoveToPoint(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::SyncActionNode(name, config), node_(params.nh)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::OutputPort<double>("orientation", "The orientation to spin to before traveling"),
        BT::OutputPort<double>("distance", "The distance that needs to be traveled"),
        BT::InputPort<double>("gap_to_point", "How much gap to leave to the point in m"),
        BT::InputPort<geometry_msgs::msg::Point>("point", "The point to move to")
      };
    }

    BT::NodeStatus tick() override
    {
      geometry_msgs::msg::Point point;
      double gap_to_point;
      double remaining_distance;
      double orientation;
      getInput("point", point);
      getInput("gap_to_point", gap_to_point);
      getInput("orientation", orientation);
      getInput("distance", remaining_distance);

      // calculate the distance to the point
      double distance_to_move = sqrt(pow(point.x, 2) + pow(point.y, 2)) - gap_to_point;
      if (distance_to_move < 0) {
        RCLCPP_ERROR(node_->get_logger(), "Distance to move is negative: %.2f", distance_to_move);
        return BT::NodeStatus::FAILURE;
      }

      // calculate the orientation in degree to the point
      orientation = atan2(point.y, point.x) * 180 / M_PI;

      RCLCPP_INFO(node_->get_logger(), "Move to point: %.2f, %.2f; distance: %.2f; orientation: %.2f", point.x, point.y, distance_to_move, orientation);
      setOutput("distance", distance_to_move);
      setOutput("orientation", orientation);

      return BT::NodeStatus::SUCCESS;
    }

  private:
    rclcpp::Node::SharedPtr node_;
};


/// @brief Register custom nodes with the BehaviorTreeFactory
void registerNavigationCtrlNodes(BT::BehaviorTreeFactory& factory, const BT::RosNodeParams& params)
{
  factory.registerNodeType<NavCmdSetInitPosition>("NavCmdSetInitPosition", params);
  factory.registerNodeType<NavCmdGoToPose>("NavCmdGoToPose", params);
  factory.registerNodeType<NavCmdDriveOnHeading>("NavCmdDriveOnHeading", params);
  factory.registerNodeType<NavCmdBackUp>("NavCmdBackUp", params);
  factory.registerNodeType<NavCmdSpin>("NavCmdSpin", params);
  factory.registerNodeType<NavCmdGetMoveToPoint>("NavCmdGetMoveToPoint", params);
}

// create plugins that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
  registerNavigationCtrlNodes(factory, params);
}


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;

  auto navigation_ctrl_node = rclcpp::Node::make_shared("NavigationCtrl");
  BT::RosNodeParams params(navigation_ctrl_node);
  // params.server_timeout = std::chrono::seconds(60);
  params.wait_for_server_timeout = std::chrono::seconds(10);
  registerNavigationCtrlNodes(factory, params);

  // create TreeNode model for Groot and save to file
  std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/navigation_ctrl/src/bt_navigation_ctrl_models.xml");
  file << BT::writeTreeNodesModelXML(factory);
  file.close();

  auto tree = factory.createTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/navigation_ctrl_tree.xml");

  tree.tickWhileRunning();


  return 0;
}
