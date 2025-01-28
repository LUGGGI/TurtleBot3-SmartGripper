/**
 * This node subscribes to the goal_pose topic and moves the OpenManipulator-X to the desired pose.
 * 
 * Publish to goal_pose with:
 * ros2 topic pub /arm_control/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.166, y: 0.0, z: 0.06}, orientation: {x: 0.0, y: 0.68, z: 0.0, w: 0.733}}" --once
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>

// using moveit::planning_interface::MoveGroupInterface;

class ArmControl : public rclcpp::Node
{
    public:
        ArmControl() : Node("arm_control")
        {
            // subscribe to the goal_pose topic
            subscription_ = this->create_subscription<geometry_msgs::msg::Pose>(
                "arm_control/goal_pose", 
                10, 
                std::bind(&ArmControl::goal_pose_callback, this, std::placeholders::_1));
                
            RCLCPP_INFO(this->get_logger(), "Arm Control Node Started!");
        }

        /// Initialize the MoveGroupInterface, has to be separate from the constructor to use same Node
        void create_move_group_interface() 
        {
            move_group_interface = std::make_shared<moveit::planning_interface::MoveGroupInterface>(this->rclcpp::Node::shared_from_this(), "arm");
        }

    private:

        void goal_pose_callback(const geometry_msgs::msg::Pose::SharedPtr goal_pose) 
        {
            // Set the target pose
            move_group_interface->setPoseTarget(*goal_pose);

            // Create a plan to that target pose
            auto [success, plan] = [this]{
                moveit::planning_interface::MoveGroupInterface::Plan msg;
                auto const ok = static_cast<bool>(move_group_interface->plan(msg));
                return std::make_pair(ok, msg);
            }();

            // Execute the plan
            if(success) {
                move_group_interface->execute(plan);
            } else {
                RCLCPP_ERROR(this->get_logger(), "Planing failed!");
            }
        }

        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr subscription_;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface;
};

int main(int argc, char ** argv) 
{
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Starting Arm Control Node...");
    rclcpp::init(argc, argv);
    std::shared_ptr<ArmControl> node = std::make_shared<ArmControl>();
    node->create_move_group_interface();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
