/**
 * This node subscribes to the goal_pose topic and moves the OpenManipulator-X to the desired pose.
 * 
 * Moveit core needs to be running: ros2 launch turtlebot3_manipulation_moveit_config moveit_core.launch.py
 * 
 * Publish to goal_pose with:
 * ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.166, y: 0.0, z: 0.06}, orientation: {x: 0.0, y: 0.68, z: 0.0, w: 0.733}}" 
 * by setting w to 1 the orientation will be calculated from x=roll, y=pitch, z=yaw
 */

/*
Max forward postion:
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.28, y: 0.0, z: 0.25}, orientation: {y: 0, w: 0}}" 
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{orientation: {y: 0.15}, position: {x: 0.29, y: 0.0, z: 0.19}}" 

Max side position:
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{orientation: {y: 0.15}, position: {x: 0.25, y: 0.15, z: 0.
19}}"

Home position:
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.06, y: 0.0, z: 0.25}, orientation: {y: 0.15, w: 0}}" 

Shutdown position:
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{orientation: {y: 0}, position: {x: 0.06, y: 0, z: 0.23}}"


*/
#include <iostream>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <moveit_msgs/msg/orientation_constraint.hpp>
#include <moveit_msgs/msg/constraints.hpp>
// using moveit::planning_interface::MoveGroupInterface;

// offset between position of connection of arm to robot and origin of coordinate system
#define ORIGIN_OFFSET_X 0.08

class ArmControl : public rclcpp::Node
{
    public:
        ArmControl() : Node("arm_control")
        {
            // fixes problems with getting pose from the robot
            this->set_parameter(rclcpp::Parameter("use_sim_time", true));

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
            move_group_interface->startStateMonitor();
            // set orientation tolerance
            move_group_interface->setGoalOrientationTolerance(0.002);

            move_group_interface->setPlanningTime(10);
            move_group_interface->setNumPlanningAttempts(10);


            
        }

    private:

        void goal_pose_callback(const geometry_msgs::msg::Pose::SharedPtr goal_pose) 
        {
            RCLCPP_ERROR(this->get_logger(), "Received new goal pose!");

            auto current_pose = get_current_pose();

            if (goal_pose.get()->orientation.w == 1) {
                // calculate the yaw by using arc tan(x/y)
                goal_pose.get()->orientation.z = atan2(goal_pose.get()->position.y, goal_pose.get()->position.x + ORIGIN_OFFSET_X);

                // get Quaternion from rpy positions
                tf2::Quaternion q;
                q.setRPY(
                    goal_pose.get()->orientation.x,
                    goal_pose.get()->orientation.y,
                    goal_pose.get()->orientation.z);
                q.normalize();
                goal_pose.get()->orientation = tf2::toMsg(q);
            }

            move_group_interface->setPoseTarget(*goal_pose);

            
 
            // print the target pose
            geometry_msgs::msg::PoseStamped pose = move_group_interface->getPoseTarget();
            RCLCPP_WARN(this->get_logger(), "Target pose: x=%.3f, y=%.3f, z=%.3f,\n ox=%.3f, oy=%.3f, oz=%.3f, ow=%.3f", 
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z, 
                pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w);

            // Create a plan to that target pose
            auto [success, plan] = [this]{
                moveit::planning_interface::MoveGroupInterface::Plan msg;
                auto const ok = static_cast<bool>(move_group_interface->plan(msg));
                return std::make_pair(ok, msg);
            }();

            // Execute the plan
            if(success) {
                // ask the user to press enter to move the robot
                if (ask_for_execution) {
                    RCLCPP_INFO(this->get_logger(), "Press Enter to move the robot or q to abort...     (enter c to never ask again)");
                    char input = std::cin.get();
                    if (input == 'q') {
                        RCLCPP_INFO(this->get_logger(), "Aborted!");
                        return;
                    }
                    else if (input == 'c') {
                        ask_for_execution = false;
                    }
                    
                }
                move_group_interface->execute(plan);
            } else {
                RCLCPP_ERROR(this->get_logger(), "Planing failed!");
            }
            
        }

        /// return current pose and print it
        geometry_msgs::msg::PoseStamped get_current_pose() {
            // ignore the first
            move_group_interface->startStateMonitor();

            geometry_msgs::msg::PoseStamped current_pose = move_group_interface->getCurrentPose();
            auto current_rpy = move_group_interface->getCurrentRPY();

            RCLCPP_WARN(this->get_logger(), "Current pose: x=%.3f, y=%.3f, z=%.3f,\n ox=%.3f, oy=%.3f, oz=%.3f, ow=%.3f,\n r=%.3f, p=%.3f, y=%.3f", 
                current_pose.pose.position.x, current_pose.pose.position.y, current_pose.pose.position.z, 
                current_pose.pose.orientation.x, current_pose.pose.orientation.y, current_pose.pose.orientation.z, current_pose.pose.orientation.w, current_rpy[0], current_rpy[1], current_rpy[2]);
            return current_pose;
        }

        bool ask_for_execution = true;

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
