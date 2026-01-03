#include <string>
#include <memory>
#include <fstream>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/drive_on_heading.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include "turtlebot_interfaces/action/nav_set_init_pose.hpp"
#include "turtlebot_interfaces/action/nav_go_to_pose.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "behaviortree_ros2/bt_action_node.hpp"
#include "behaviortree_ros2/bt_service_node.hpp"
#include "behaviortree_ros2/bt_topic_pub_node.hpp"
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
      : BT::RosActionNode<T>(name, config, params)
    {
      BT::RosActionNode<T>::setActionName(action_name);
    }
};


class NavCmdSetInitPose : public BT::RosTopicPubNode<geometry_msgs::msg::PoseWithCovarianceStamped>
{
  public:
    NavCmdSetInitPose(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosTopicPubNode<geometry_msgs::msg::PoseWithCovarianceStamped>(name, config, [&params] {
        BT::RosNodeParams updated_params = params;
        // using lambda expression to set the action server name
        updated_params.default_port_value = "initialpose";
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

    bool setMessage(geometry_msgs::msg::PoseWithCovarianceStamped& msg) override
    {
      msg.header.stamp = node_->now();
      msg.header.frame_id = "map";
            
      double orientation;
      getInput("x", msg.pose.pose.position.x);
      getInput("y", msg.pose.pose.position.y);
      getInput("orientation", orientation);

      // get the quaternion from orientation
      tf2::Quaternion quaternion;
      quaternion.setRPY(0, 0, orientation * M_PI / 180);
      msg.pose.pose.orientation = tf2::toMsg(quaternion);

      RCLCPP_INFO(node_->get_logger(), "Setting initial pose: %.2f, %.2f, %.2f; q: (%.2f, %.2f, %.2f, %.2f)", msg.pose.pose.position.x, msg.pose.pose.position.y, orientation, msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w);

      return true;
    }
};


class NavCmdWaitUntilNav2Active : public BT::StatefulActionNode
{
  public:
    NavCmdWaitUntilNav2Active(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::StatefulActionNode(name, config), node_(params.nh)
    {
      client_ = node_->create_client<lifecycle_msgs::srv::GetState>("/bt_navigator/get_state");
    }

    static BT::PortsList providedPorts()
    {
      return{
        BT::InputPort<int>("timeout", 10, "The time to wait for the navigation2 to become active in seconds")
      };
    }

    BT::NodeStatus onStart() override
    {
      getInput("timeout", timeout_);
      RCLCPP_INFO(node_->get_logger(), "Waiting for navigation2 to become active (max %d s)", timeout_);
      start_time_ = node_->now();
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      // check if max time has passed
      if (node_->now() - start_time_ > rclcpp::Duration::from_seconds(timeout_)) {
        RCLCPP_ERROR(node_->get_logger(), "Navigation2 did not become active within %d s", timeout_);
        return BT::NodeStatus::FAILURE;
      }

      // creating request (is empty)
      auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();

      while (!client_->wait_for_service(std::chrono::seconds(1))) {
        if (!rclcpp::ok()) {
          RCLCPP_ERROR(node_->get_logger(), "Interrupted while waiting for the service. Exiting.");
          return BT::NodeStatus::FAILURE;
        }
        RCLCPP_INFO(node_->get_logger(), "service not available, waiting again...");
      }

      // send request
      auto state = client_->async_send_request(request);
      // wait for response
      auto future_return_code = rclcpp::spin_until_future_complete(node_, state);
      if (future_return_code != rclcpp::FutureReturnCode::SUCCESS) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to call service /bt_navigator/get_state");
        client_->remove_pending_request(state);
        return BT::NodeStatus::FAILURE;
      }
      if (state.get()->current_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        RCLCPP_INFO(node_->get_logger(), "Navigation2 is active");
        return BT::NodeStatus::SUCCESS;
      }

      // wait for next tick
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      RCLCPP_INFO(node_->get_logger(), "WaitUntilNav2Active Halted!");
    }

  private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr client_;

    unsigned int timeout_;
    rclcpp::Time start_time_;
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
        BT::InputPort<std::string>("pose", "{pose}", "The x, y, and yaw of the goal pose, separated by semicolons")
      };
    }

    bool setGoal(RosActionNode::Goal& goal) override
    {
      goal.pose.header.frame_id = "map";
      if (auto node = this->node_.lock()) {
        goal.pose.header.stamp = node->now();
        last_feedback_print_time_ = node->now();
      } else {
        throw BT::RuntimeError("Failed to lock node_ weak pointer");
      }

      auto expected = getInput<std::string>("pose");
      if (!expected) {
        throw BT::RuntimeError("Missing required input [pose]: ", expected.error());
      }

      auto parts = BT::splitString(expected.value(), ';');
      if (parts.size() != 3) {
        throw BT::RuntimeError("Invalid input [pose]: ", expected.error());
      }
      goal.pose.pose.position.x = BT::convertFromString<double>(parts[0]);
      goal.pose.pose.position.y = BT::convertFromString<double>(parts[1]);
      double yaw = BT::convertFromString<double>(parts[2]);

      // get the quaternion from orientation
      tf2::Quaternion quaternion;
      quaternion.setRPY(0, 0, yaw * M_PI / 180);
      goal.pose.pose.orientation = tf2::toMsg(quaternion);
      
      RCLCPP_INFO(logger(), "Go to pose %.2f, %.2f, %.2f; q: (%.2f, %.2f, %.2f, %.2f)", goal.pose.pose.position.x, goal.pose.pose.position.y, yaw, goal.pose.pose.orientation.x, goal.pose.pose.orientation.y, goal.pose.pose.orientation.z, goal.pose.pose.orientation.w);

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
      current_pose_ = feedback->current_pose;
      if (auto node = this->node_.lock()) {
        if (node->now() - last_feedback_print_time_ > rclcpp::Duration::from_seconds(1)) {
          last_feedback_print_time_ = node->now();
          RCLCPP_INFO(logger(), "GoToPose feedback: remaining distance: %f, number of reattempts: %d", feedback->distance_remaining, feedback->number_of_recoveries);
        }
      } else {
        throw BT::RuntimeError("Failed to lock node_ weak pointer");
      }
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override
    {
      RCLCPP_ERROR(logger(), "Failed to go to pose: %s. Error: %s", print_pose(current_pose_).c_str(), toStr(error));
      return BT::NodeStatus::FAILURE;
    }

  private:
    geometry_msgs::msg::PoseStamped current_pose_;
    rclcpp::Time last_feedback_print_time_;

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

      current_distance_ = -1;
      if (auto node = this->node_.lock()) {
        last_feedback_print_time_ = node->now();
      } else {
        throw BT::RuntimeError("Failed to lock node_ weak pointer");
      }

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
      if (auto node = this->node_.lock()) {
        if (node->now() - last_feedback_print_time_ > rclcpp::Duration::from_seconds(1)) {
          last_feedback_print_time_ = node->now();
          RCLCPP_INFO(BT::RosActionNode<T2>::logger(), "%s: distance traveled: %f m", action_name.c_str(), current_distance_);
        }
      } else {
        throw BT::RuntimeError("Failed to lock node_ weak pointer");
      }
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override
    {
      RCLCPP_ERROR(BT::RosActionNode<T2>::logger(), "%s failed after %f m. Error: %s", action_name.c_str(), current_distance_, toStr(error));
      return BT::NodeStatus::FAILURE;
    }

  private:
    std::string action_name;
    double current_distance_;
    rclcpp::Time last_feedback_print_time_;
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
      if (auto node = this->node_.lock()) {
        last_feedback_print_time_ = node->now();
      } else {
        throw BT::RuntimeError("Failed to lock node_ weak pointer");
      }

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
      if (auto node = this->node_.lock()) {
        if (node->now() - last_feedback_print_time_ > rclcpp::Duration::from_seconds(1)) {
          last_feedback_print_time_ = node->now();
          RCLCPP_INFO(logger(), "Feedback: yaw rotated: %f degrees", current_yaw_);
        }
      } else {
        throw BT::RuntimeError("Failed to lock node_ weak pointer");
      }
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override
    {
      setOutput("final_yaw", current_yaw_);
      RCLCPP_ERROR(logger(), "Failed to spin after %f degree. Error: %s", current_yaw_, toStr(error));
      return BT::NodeStatus::FAILURE;
    }

  private:
    double current_yaw_;
    rclcpp::Time last_feedback_print_time_;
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


class NavCmdKeepoutToggle : public BT::RosServiceNode<std_srvs::srv::SetBool>
{
  public:
    NavCmdKeepoutToggle(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
      : BT::RosServiceNode<std_srvs::srv::SetBool>(name, config, params)
    {
      BT::RosServiceNode<std_srvs::srv::SetBool>::setServiceName("/local_costmap/keepout_filter/toggle_filter");
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::InputPort<bool>("enable", true, "true to enable the keepout zone, false to disable")
      };
    }

    bool setRequest(Request::SharedPtr& request) override 
    {
      getInput("enable", enable_);
      request->data = enable_;
      return true;
    }

    BT::NodeStatus onResponseReceived(const Response::SharedPtr& response) override
    {
      if (response->success) {
        if (enable_) {
          RCLCPP_INFO(logger(), "Enabled keepout zone");
        } else {
          RCLCPP_INFO(logger(), "Disabled keepout zone");
        }
        return BT::NodeStatus::SUCCESS;
      } else {
        RCLCPP_ERROR(logger(), "Failed to toggle keepout zone: %s", response->message.c_str());
        return BT::NodeStatus::FAILURE;
      }
    }

    BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override
    {
      RCLCPP_ERROR(logger(), "Failed to toggle keepout zone. Error: %s", toStr(error));
      return BT::NodeStatus::FAILURE;
    }

  private:
    bool enable_;
};


template <typename T>
class QueueValues : public BT::SyncActionNode
{
  public:
    QueueValues(const std::string& name, const BT::NodeConfiguration& config)
    : BT::SyncActionNode(name, config)
    {
      auto raw_port = getRawPortValue("queue");
      if(!isBlackboardPointer(raw_port)){
        convertFromString(raw_port);
      } else {
        auto expected = getInput<BT::StringView>("queue");
        if (!expected) {
          throw BT::RuntimeError("The queue port must be a static string. Error: ", expected.error());
        }
        convertFromString(BT::StringView(expected.value()));
      }
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::InputPort<BT::StringView>("queue", "The queue of values to output, will loop through the values"),
        BT::OutputPort<T>("value")
      };
    }

    BT::NodeStatus tick() override
    {
      if(current_queue_.empty()){
        current_queue_ = static_queue_;
      }
      
      setOutput("value", current_queue_.back());
      current_queue_.pop_back();
      return BT::NodeStatus::SUCCESS;
    }
  private:
    std::vector<T> current_queue_;
    std::vector<T> static_queue_;

    void convertFromString(BT::StringView str)
    {
      auto parts = BT::splitString(str, ';');
      for(const BT::StringView& part : parts)
      {
        static_queue_.push_back(BT::convertFromString<T>(part));
      }
    }
};


/// @brief Register custom nodes with the BehaviorTreeFactory
void registerNavCmdNodes(BT::BehaviorTreeFactory& factory, const BT::RosNodeParams& params)
{
  factory.registerNodeType<NavCmdSetInitPose>("NavCmdSetInitPose", params);
  factory.registerNodeType<NavCmdWaitUntilNav2Active>("NavCmdWaitUntilNav2Active", params);
  factory.registerNodeType<NavCmdGoToPose>("NavCmdGoToPose", params);
  factory.registerNodeType<NavCmdDriveForward>("NavCmdDriveForward", params);
  factory.registerNodeType<NavCmdDriveBackward>("NavCmdDriveBackward", params);
  factory.registerNodeType<NavCmdTurn>("NavCmdTurn", params);
  factory.registerNodeType<NavCmdGetMoveToPoint>("NavCmdGetMoveToPoint", params);
  factory.registerNodeType<NavCmdKeepoutToggle>("NavCmdKeepoutToggle", params);
  factory.registerNodeType<QueueValues<double>>("QueueDouble");
}

// create plugins that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
  registerNavCmdNodes(factory, params);
}


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;

  auto navigation_ctrl_node = rclcpp::Node::make_shared("NavigationCtrl");
  BT::RosNodeParams params(navigation_ctrl_node);
  // params.server_timeout = std::chrono::seconds(60);
  params.wait_for_server_timeout = std::chrono::seconds(10);
  registerNavCmdNodes(factory, params);

  // create TreeNode model for Groot and save to file
  std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/navigation_ctrl/src/bt_navigation_ctrl_models.xml");
  file << BT::writeTreeNodesModelXML(factory);
  file.close();

  auto tree = factory.createTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/navigation_ctrl_tree.xml");

  tree.tickWhileRunning();


  return 0;
}
