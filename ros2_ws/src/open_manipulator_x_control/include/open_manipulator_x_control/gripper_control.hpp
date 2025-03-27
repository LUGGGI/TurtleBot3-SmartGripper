#ifndef GRIPPER_CONTROL_HPP
#define GRIPPER_CONTROL_HPP

#include <rclcpp/rclcpp.hpp>

#include <moveit/move_group_interface/move_group_interface.h>

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_ros2/plugins.hpp"

/// @brief GripperControl, this class will open and close the gripper
class GripperControl
{
    public:
        GripperControl(const std::shared_ptr<rclcpp::Node>& node);
        ~GripperControl();

        /// @brief open the gripper
        /// @return True if the gripper was opened, false for failed planing request
        bool open_gripper();

        /// @brief close the gripper
        /// @return True if the gripper was closed, false for failed planing request
        bool close_gripper();

    private:

        /// @brief set the gripper to the desired target
        bool set_gripper_to(const std::string& target);

        std::shared_ptr<rclcpp::Node> node_;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface;
};

/// @brief BTGripperOpenNode, this class will open the gripper
class BTGripperOpenNode : public BT::ThreadedAction
{
    public:
        BTGripperOpenNode(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params);

        BT::NodeStatus tick() override;

        static BT::PortsList providedPorts(){return {};}
    
    private:
        rclcpp::Node::SharedPtr node_;
        std::shared_ptr<GripperControl> gripper_control;
};

/// @brief BTGripperCloseNode, this class will close the gripper
class BTGripperCloseNode : public BT::ThreadedAction
{
    public:
        BTGripperCloseNode(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params);

        BT::NodeStatus tick() override;

        static BT::PortsList providedPorts(){return {};}
    
    private:
        rclcpp::Node::SharedPtr node_;
        std::shared_ptr<GripperControl> gripper_control;
};


#endif // GRIPPER_CONTROL_HPP