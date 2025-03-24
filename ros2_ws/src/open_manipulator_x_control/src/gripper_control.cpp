#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "../include/open_manipulator_x_control/gripper_control.hpp"
#include "behaviortree_cpp/bt_factory.h"


GripperControl::GripperControl()
{
    // create ROS node
    node_ = std::make_shared<rclcpp::Node>("GripperControl", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

    RCLCPP_INFO(node_->get_logger(), "Gripper Control Node Started!");

    move_group_interface = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, "gripper");

}

GripperControl::~GripperControl()
{
    RCLCPP_INFO(node_->get_logger(), "Gripper Control Node Stopped!");
}

/// @brief open the gripper
/// @return True if the gripper was opened, false for failed planing request
bool GripperControl::open_gripper() 
{
    return set_gripper_to("open");
}

/// @brief close the gripper
/// @return True if the gripper was closed, false for failed planing request
bool GripperControl::close_gripper() 
{
    return set_gripper_to("close");
}

bool GripperControl::set_gripper_to(const std::string& target) 
{
    // set the target pose
    move_group_interface->setNamedTarget(target);

    // Create a plan to that target pose
    auto [success, plan] = [this]{
        moveit::planning_interface::MoveGroupInterface::Plan msg;
        auto const ok = static_cast<bool>(move_group_interface->plan(msg));
        return std::make_pair(ok, msg);
    }();

    // Execute the plan
    if(success) {
        move_group_interface->execute(plan);
        return true;
    }

    RCLCPP_ERROR(node_->get_logger(), "Planing failed!");
    return false;
}


BTGripperOpenNode::BTGripperOpenNode(const std::string& name)
    : BT::ThreadedAction(name, {})
{
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Gripper Open Node Started!");
}

BT::NodeStatus BTGripperOpenNode::tick()
{
    // if node is not spinning, start spinning
    if (gripper_control == nullptr) {
        gripper_control = std::make_shared<GripperControl>();
    }
    
    // open the gripper
    if (gripper_control->open_gripper() == false) {
        return BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::SUCCESS;
}


BTGripperCloseNode::BTGripperCloseNode(const std::string& name)
    : BT::ThreadedAction(name, {})
{
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Gripper Close Node Started!");
}

BT::NodeStatus BTGripperCloseNode::tick()
{
    // if node is not spinning, start spinning
    if (gripper_control == nullptr) {
        gripper_control = std::make_shared<GripperControl>();
    }
    
    // close the gripper
    if (gripper_control->close_gripper() == false) {
        return BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::SUCCESS;
}


// create plugin that can be loaded at run-time
BT_REGISTER_NODES(factory)
{
    factory.registerNodeType<BTGripperOpenNode>("GripperOpen");
    factory.registerNodeType<BTGripperCloseNode>("GripperClose");
}