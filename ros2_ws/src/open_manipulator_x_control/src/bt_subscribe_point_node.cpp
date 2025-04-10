#include "../include/open_manipulator_x_control/bt_subscribe_point_node.hpp"
#include "behaviortree_ros2/plugins.hpp"

/// get message that was published on the topic
BT::NodeStatus BTSubscribePointNode::onTick(const std::shared_ptr<geometry_msgs::msg::Point>& last_msg)
{
    if (!last_msg) {
        RCLCPP_ERROR(logger(), "No message received!");
        return BT::NodeStatus::FAILURE;
    }
    RCLCPP_INFO(logger(), "Received point: %.4f, %.4f", last_msg->x, last_msg->y);
    setOutput<geometry_msgs::msg::Point>("point", *last_msg);
    return BT::NodeStatus::SUCCESS;
}

// create plugin that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
    factory.registerNodeType<BTSubscribePointNode>("SubscribePoint", params);
}