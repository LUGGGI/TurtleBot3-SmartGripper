#include "../include/scan2position/bt_publish_point_node.hpp"
#include "behaviortree_ros2/plugins.hpp"

/// set message that is published on tick    
bool BTPublishPointNode::setMessage(geometry_msgs::msg::Point& msg)
{
    BT::Expected<geometry_msgs::msg::Point> point = getInput<geometry_msgs::msg::Point>("point");
    if (!point) {
        throw BT::RuntimeError("missing required input [point]: ", point.error());
    }
    msg = point.value();
    RCLCPP_DEBUG(node_->get_logger(), "Publishing point: %.4f, %.4f", msg.x, msg.y);
    return true;
}

// create plugin that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
    factory.registerNodeType<BTPublishPointNode>("PublishPoint", params);
}