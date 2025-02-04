/**
 * This node subscribes to the goal_pose topic and moves the OpenManipulator-X to the desired pose.
 * 
 * Publish to goal_pose with:
 * ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.166, y: 0.0, z: 0.06}, orientation: {x: 0.0, y: 0.68, z: 0.0, w: 0.733}}" 
 * by setting w to 0 the orientation will be calculated from x=roll, y=pitch, z=yaw
 */

/*
Max forward postion:
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.28, y: 0.0, z: 0.25}, orientation: {y: 0, w: 0}}" 
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.29, y: 0.0, z: 0.19}, orientation: {y: 0.15, w: 0}}" 

Home position:
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{position: {x: 0.06, y: 0.0, z: 0.25}, orientation: {y: 0.15, w: 0}}" 


for yaw of 45° min tolerance=0.17

For 90° min z=0.04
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
            // set orientation tolerance
            move_group_interface->setGoalOrientationTolerance(0.01);

            move_group_interface->setPlanningTime(10);
            move_group_interface->setNumPlanningAttempts(10);


            
        }

    private:

        void goal_pose_callback(const geometry_msgs::msg::Pose::SharedPtr goal_pose) 
        {

            // if (goal_pose.get()->position.y != 0) {
            //     // calculate the yaw by using arc tan(x/y)
            //     goal_pose.get()->orientation.z = atan2(goal_pose.get()->position.x, goal_pose.get()->position.y);
            // }
            
            // tf2::Quaternion q;
            // q.setRPY(
            //     goal_pose.get()->orientation.x,
            //     goal_pose.get()->orientation.y,
            //     yaw);
            // q.normalize();

            // if (goal_pose.get()->orientation.w == 0 || goal_pose.get()->position.y != 0){
            //     goal_pose.get()->orientation = tf2::toMsg(q);
            // }

            
            // // print the goal pose with orientation
            // RCLCPP_WARN(this->get_logger(), "Received goal x=%.3f, y=%.3f, z=%.3f, ox=%.3f, oy=%.3f, oz=%.3f, ow=%.3f", 
            //     goal_pose.get()->position.x, goal_pose.get()->position.y, goal_pose.get()->position.z, 
            //     goal_pose.get()->orientation.x, goal_pose.get()->orientation.y, goal_pose.get()->orientation.z, goal_pose.get()->orientation.w);
            

            // Set the target pose
            // move_group_interface->setPoseTarget(*goal_pose);
            

            // set orientation constraints
            moveit_msgs::msg::OrientationConstraint orientation_constraint;
            orientation_constraint.header.frame_id = move_group_interface->getPoseReferenceFrame();
            orientation_constraint.link_name = move_group_interface->getEndEffectorLink();

            orientation_constraint.orientation = move_group_interface->getCurrentPose().pose.orientation;
            orientation_constraint.absolute_x_axis_tolerance = 0.4;
            orientation_constraint.absolute_y_axis_tolerance = 0.4;
            orientation_constraint.absolute_z_axis_tolerance = 0.4;
            orientation_constraint.weight = 1.0;

            moveit_msgs::msg::Constraints orientation_constraints;
            orientation_constraints.orientation_constraints.emplace_back(orientation_constraint);

            move_group_interface->setPathConstraints(orientation_constraints);
            
            move_group_interface->setPositionTarget(goal_pose.get()->position.x, goal_pose.get()->position.y, goal_pose.get()->position.z);

            // if (goal_pose.get()->orientation.w != -1) {
            //     move_group_interface->setRPYTarget(goal_pose.get()->orientation.x, goal_pose.get()->orientation.y, goal_pose.get()->orientation.z);
            // }
            // print the target pose
            geometry_msgs::msg::PoseStamped pose = move_group_interface->getPoseTarget();
            RCLCPP_WARN(this->get_logger(), "Target pose: x=%.3f, y=%.3f, z=%.3f, ox=%.3f, oy=%.3f, oz=%.3f, ow=%.3f", 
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
            sleep(3);
            get_current_pose();
        }

        /// return current pose and print it
        geometry_msgs::msg::PoseStamped get_current_pose() {
            // ignore the first
            move_group_interface->getCurrentPose();

            geometry_msgs::msg::PoseStamped current_pose = move_group_interface->getCurrentPose();
            RCLCPP_WARN(this->get_logger(), "Current pose: x=%.3f, y=%.3f, z=%.3f, ox=%.3f, oy=%.3f, oz=%.3f, ow=%.3f", 
                current_pose.pose.position.x, current_pose.pose.position.y, current_pose.pose.position.z, 
                current_pose.pose.orientation.x, current_pose.pose.orientation.y, current_pose.pose.orientation.z, current_pose.pose.orientation.w);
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
