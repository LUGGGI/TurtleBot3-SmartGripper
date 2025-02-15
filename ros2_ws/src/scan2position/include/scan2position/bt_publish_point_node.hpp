#ifndef SCAN2POSITION_BT_PUBLISH_POINT_NODE_HPP_
#define SCAN2POSITION_BT_PUBLISH_POINT_NODE_HPP_

#include "geometry_msgs/msg/point.hpp"
#include "behaviortree_ros2/bt_topic_pub_node.hpp"

/// @brief PublishPointBTNode, this class will publish a point to a topic, point and topic are inputs
class BTPublishPointNode : public BT::RosTopicPubNode<geometry_msgs::msg::Point>
{
    public:
        BTPublishPointNode(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
              : BT::RosTopicPubNode<geometry_msgs::msg::Point>(name, config, params)
        {
        }

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<geometry_msgs::msg::Point>("point", "The point to publish"),
                BT::InputPort<std::string>("topic_name", "The topic to publish to")
            };
        }

        bool setMessage(geometry_msgs::msg::Point& msg) override;
};

#endif  // SCAN2POSITION_BT_PUBLISH_POINT_NODE_HPP_