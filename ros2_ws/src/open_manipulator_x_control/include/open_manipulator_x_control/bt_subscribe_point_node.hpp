#ifndef OPEN_MANIPULATOR_X_CONTROL_BT_SUBSCRIBE_POINT_NODE_HPP_
#define OPEN_MANIPULATOR_X_CONTROL_BT_SUBSCRIBE_POINT_NODE_HPP_

#include "geometry_msgs/msg/point.hpp"
#include "behaviortree_ros2/bt_topic_sub_node.hpp"

/// @brief SubscribePointBTNode, this class will subscribe to a point topic
class BTSubscribePointNode : public BT::RosTopicSubNode<geometry_msgs::msg::Point>
{
    public:
        BTSubscribePointNode(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
            : RosTopicSubNode<geometry_msgs::msg::Point>(name, config, params)
        {
            RCLCPP_INFO(logger(), "SubscribePoint Node Started!");
        }

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<std::string>("topic_name", "The topic to subscribe to"),
                BT::OutputPort<geometry_msgs::msg::Point>("point", "The point that was received from the topic")
            };
        }

        BT::NodeStatus onTick(const std::shared_ptr<geometry_msgs::msg::Point>& last_msg) override;
};


#endif  // OPEN_MANIPULATOR_X_CONTROL_BT_SUBSCRIBE_POINT_NODE_HPP_