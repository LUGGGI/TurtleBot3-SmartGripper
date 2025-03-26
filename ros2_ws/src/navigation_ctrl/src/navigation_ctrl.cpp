#include <string>
#include <memory>
#include <fstream>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav2_msgs/srv/set_initial_pose.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/drive_on_heading.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include "turtlebot_interfaces/action/nav_set_init_pose.hpp"
#include "turtlebot_interfaces/action/nav_go_to_pose.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "behaviortree_ros2/bt_action_node.hpp"
#include "behaviortree_ros2/bt_service_node.hpp"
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


class NavCmdSetInitPose : public BT::RosServiceNode<nav2_msgs::srv::SetInitialPose>
{
  public:
    NavCmdSetInitPose(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosServiceNode<nav2_msgs::srv::SetInitialPose>(name, config, [&params] {
        BT::RosNodeParams updated_params = params;
        // using lambda expression to set the action server name
        updated_params.default_port_value = "initialpose ";
        return updated_params; 
      }())
    {
    }

    static BT::PortsList providedPorts()
    {
      return{
        BT::InputPort<double>("orientation", 0, "The orientation of the initial pose in degrees"),
        BT::InputPort<double>("y", 0, "The y position of the initial pose"),
        BT::InputPort<double>("x", 0.15, "The x position of the initial pose")
      };
    }

    bool setRequest(Request::SharedPtr& request) override
    {
      double orientation;
      getInput("x", request->pose.pose.pose.position.x);
      getInput("y", request->pose.pose.pose.position.y);
      getInput("orientation", orientation);

      // get the quaternion from orientation
      tf2::Quaternion quaternion;
      quaternion.setRPY(0, 0, orientation * M_PI / 180);
      request->pose.pose.pose.orientation = tf2::toMsg(quaternion);

      RCLCPP_INFO(logger(), "Set initial pose: %.2f, %.2f, %.2f; q: (%.2f, %.2f, %.2f, %.2f)", request->pose.pose.pose.position.x, request->pose.pose.pose.position.y, orientation, request->pose.pose.pose.orientation.x, request->pose.pose.pose.orientation.y, request->pose.pose.pose.orientation.z, request->pose.pose.pose.orientation.w);

      return true;
    }

    BT::NodeStatus onResponseReceived(const Response::SharedPtr& response) override
    {
      response->structure_needs_at_least_one_member;  // suppress warning
      RCLCPP_INFO(logger(), "Initial pose set.");
      return BT::NodeStatus::SUCCESS;
    }
};


class NavCmdGoToPose : public NavCmdBaseClass<nav2_msgs::action::NavigateToPose>
{
  public:
    NavCmdGoToPose(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : NavCmdBaseClass<nav2_msgs::action::NavigateToPose>(name, config, params, "navigate_to_pose")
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
      getInput("x", goal.pose.pose.position.x);
      getInput("y", goal.pose.pose.position.y);
      getInput("orientation", orientation);

      // get the quaternion from orientation
      tf2::Quaternion quaternion;
      quaternion.setRPY(0, 0, orientation * M_PI / 180);
      goal.pose.pose.orientation = tf2::toMsg(quaternion);
      
      RCLCPP_INFO(logger(), "Go to pose %.2f, %.2f, %.2f; q: (%.2f, %.2f, %.2f, %.2f)", goal.pose.pose.position.x, goal.pose.pose.position.y, orientation, goal.pose.pose.orientation.x, goal.pose.pose.orientation.y, goal.pose.pose.orientation.z, goal.pose.pose.orientation.w);

      return true;
    }

    BT::NodeStatus onResultReceived(const WrappedResult& wr) override
    {
      if (wr.code == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_WARN(logger(), "Go to pose canceled: %s", print_pose(current_pose_).c_str());
        return BT::NodeStatus::FAILURE;
      }
      if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_ERROR(logger(), "Failed to go to pose: %s", print_pose(current_pose_).c_str());
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO(logger(), "Go to pose successful: %s", print_pose(current_pose_).c_str());
      return BT::NodeStatus::SUCCESS;
    }
    
    BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override
    {
      RCLCPP_INFO(logger(), "GoToPose feedback: remaining distance: %f, number of reattempts: %d", feedback->distance_remaining, feedback->number_of_recoveries);
      return BT::NodeStatus::RUNNING;
    }

  private:
    geometry_msgs::msg::PoseStamped current_pose_;

    std::string print_pose(const geometry_msgs::msg::PoseStamped& pose)
    {
      double angle = tf2::Quaternion(pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w).getAngle() * 180 / M_PI;
      return "Pose: " + std::to_string(pose.pose.position.x) + ", " + std::to_string(pose.pose.position.y) + "; yaw: " + std::to_string(angle);
    }
};


template <typename T2>
class NavCmdDrive : public NavCmdBaseClass<T2>
{
  public:
    NavCmdDrive(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params, const std::string& action_name)
      : NavCmdBaseClass<T2>(name, config, params, action_name), action_name(action_name)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::OutputPort<double>("final_distance", "{final_distance}", "The final distance, can be less than distance in case of FAILURE"),
        BT::InputPort<int>("time_allowance", 10, "The time allowed to reach the goal in seconds"),
        BT::InputPort<double>("speed", 0.1, "The speed drive up at"),
        BT::InputPort<double>("distance", "distance" "The distance to drive in m")
      };
    }

    bool setGoal(typename BT::RosActionNode<T2>::Goal& goal)
    {
      // get the heading and speed values from the input ports
      BT::TreeNode::getInput("distance", goal.target.x);
      BT::TreeNode::getInput("speed", goal.speed);
      BT::TreeNode::getInput("time_allowance", goal.time_allowance.sec);

      RCLCPP_INFO(BT::RosActionNode<T2>::logger(), "%s %.2f m on heading at %.2f m/s", action_name.c_str(), goal.target.x, goal.speed);

      return true;
    }

    BT::NodeStatus onResultReceived(const typename BT::RosActionNode<T2>::WrappedResult& wr)
    {
      BT::TreeNode::setOutput("final_distance", current_distance_);
      if (wr.code == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_WARN(BT::RosActionNode<T2>::logger(), "%s canceled after %f m", action_name.c_str(), current_distance_);
        return BT::NodeStatus::FAILURE;
      }
      if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_ERROR(BT::RosActionNode<T2>::logger(), "%s failed after %f m", action_name.c_str(), current_distance_);
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO(BT::RosActionNode<T2>::logger(), "%s successful after %d s", action_name.c_str(), wr.result->total_elapsed_time.sec);
      return BT::NodeStatus::SUCCESS;
    }
    
    BT::NodeStatus onFeedback(const std::shared_ptr<const typename BT::RosActionNode<T2>::Feedback> feedback)
    {
      current_distance_ = feedback->distance_traveled;
      RCLCPP_INFO(BT::RosActionNode<T2>::logger(), "%s: distance traveled: %f m", action_name.c_str(), current_distance_);
      return BT::NodeStatus::RUNNING;
    }

  private:
    std::string action_name;
    double current_distance_;
};


class NavCmdDriveForward : public NavCmdDrive<nav2_msgs::action::DriveOnHeading>
{
  public:
    NavCmdDriveForward(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : NavCmdDrive<nav2_msgs::action::DriveOnHeading>(name, config, params, "drive_on_heading")
    {
    }
};  


class NavCmdDriveBackward : public NavCmdDrive<nav2_msgs::action::BackUp>
{
  public:
    NavCmdDriveBackward(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : NavCmdDrive<nav2_msgs::action::BackUp>(name, config, params, "backup")
    {
    }
};


class NavCmdTurn : public NavCmdBaseClass<nav2_msgs::action::Spin>
{
  public:
    NavCmdTurn(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : NavCmdBaseClass<nav2_msgs::action::Spin>(name, config, params, "spin")
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::OutputPort<double>("final_yaw", "{final_yaw}", "The final yaw after spinning, can be less than target_yaq in case of FAILURE"),
        BT::InputPort<int>("time_allowance", 10, "The time allowed to reach the goal in seconds"),
        BT::InputPort<double>("turn_yaw", "{turn_yaw}", "The angular distance to spin in degrees")
      };
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      // get the target yaw and time allowance values from the input ports
      getInput("turn_yaw", goal.target_yaw);
      getInput("time_allowance", goal.time_allowance.sec);
      current_yaw_ = 0;

      RCLCPP_INFO(logger(), "Spin %.2f degrees", goal.target_yaw);
      goal.target_yaw *= M_PI / 180;  // convert to radians
      
      return true;
    }

    BT::NodeStatus onResultReceived(const WrappedResult& wr) override
    {
      setOutput("final_yaw", current_yaw_);
      if (wr.code == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_WARN(logger(), "Spin canceled after %f s", current_yaw_);
        return BT::NodeStatus::FAILURE;
      }
      if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_ERROR(logger(), "Failed to spin after %f degree", current_yaw_);
        return BT::NodeStatus::FAILURE;
      }
      RCLCPP_INFO(logger(), "Spin successful after %d s", wr.result->total_elapsed_time.sec);
      return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override
    {
      current_yaw_ = feedback->angular_distance_traveled * 180 / M_PI;
      RCLCPP_INFO(logger(), "Feedback: yaw rotated: %f degrees", current_yaw_);
      return BT::NodeStatus::RUNNING;
    }

  private:
    double current_yaw_;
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
  factory.registerNodeType<NavCmdSetInitPose>("NavCmdSetInitPose", params);
  factory.registerNodeType<NavCmdGoToPose>("NavCmdGoToPose", params);
  factory.registerNodeType<NavCmdDriveForward>("NavCmdDriveForward", params);
  factory.registerNodeType<NavCmdDriveBackward>("NavCmdDriveBackward", params);
  factory.registerNodeType<NavCmdTurn>("NavCmdTurn", params);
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
