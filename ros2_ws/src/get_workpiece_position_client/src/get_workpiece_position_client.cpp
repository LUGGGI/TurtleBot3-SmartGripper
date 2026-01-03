#include <behaviortree_ros2/bt_action_node.hpp>
#include "detection_interfaces/action/get_workpiece_position.hpp"

#include "behaviortree_ros2/plugins.hpp"

#include "geometry_msgs/msg/point.hpp"

// let's define these, for brevity
using Action = detection_interfaces::action::GetWorkpiecePosition;
using GoalHandleAction = rclcpp_action::ServerGoalHandle<Action>;

using namespace BT;
using Point = geometry_msgs::msg::Point;

class GetWorkpiecePositionClient: public RosActionNode<Action>
{
public:
  GetWorkpiecePositionClient(const std::string& name,
                  const NodeConfig& conf,
                  const RosNodeParams& params)
    : RosActionNode<Action>(name, conf, params)
  {}

  // The specific ports of this Derived class
  // should be merged with the ports of the base class,
  // using RosActionNode::providedBasicPorts()
  static PortsList providedPorts()
  {
    return {
        BT::OutputPort<Point>("product_point", "The positions of the selected product"),
        BT::InputPort<std::string>("product_color", "The color of the product to select"),
      };
  }

  // This is called when the TreeNode is ticked and it should
  // send the request to the action server
  bool setGoal(RosActionNode::Goal& goal) override 
  {
    // get "color" from the Input port
    getInput("product_color", goal.color);
    // return true, if we were able to set the goal correctly.
    return true;
  }
  
  // Callback executed when the reply is received.
  // Based on the reply you may decide to return SUCCESS or FAILURE.
  NodeStatus onResultReceived(const WrappedResult& wr) override
  {
    // check for Failure
    if (wr.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(logger(), "GetWorkpiecePosition action failed: %s", wr.result->error_message.c_str());
      return NodeStatus::FAILURE;
    }
    // Print point
    std::stringstream ss;
    ss << "Received product point: x=" << wr.result->position.x
        << ", y=" << wr.result->position.y
        << ", z=" << wr.result->position.z;
    RCLCPP_INFO(logger(), ss.str().c_str());
    // set output
    setOutput("product_point", wr.result->position);
    return NodeStatus::SUCCESS;
  }

  // Callback invoked when there was an error at the level
  // of the communication between client and server.
  // This will set the status of the TreeNode to either SUCCESS or FAILURE,
  // based on the return value.
  // If not overridden, it will return FAILURE by default.
  virtual NodeStatus onFailure(ActionNodeErrorCode error) override
  {
    RCLCPP_ERROR(logger(), "Error: %d", error);
    return NodeStatus::FAILURE;
  }

  // we also support a callback for the feedback, as in
  // the original tutorial.
  // Usually, this callback should return RUNNING, but you
  // might decide, based on the value of the feedback, to abort
  // the action, and consider the TreeNode completed.
  // In that case, return SUCCESS or FAILURE.
  // The Cancel request will be send automatically to the server.
  NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback)
  {
    (void) feedback;
    RCLCPP_INFO(logger(), "Feedback received");
    return NodeStatus::RUNNING;
  }
};

// create plugin that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
    factory.registerNodeType<GetWorkpiecePositionClient>("GetWorkpiecePositionClient", params);
}