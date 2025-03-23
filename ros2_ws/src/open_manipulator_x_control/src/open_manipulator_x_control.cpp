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
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{orientation: {y: 0.15}, position: {x: 0.25, y: 0.15, z: 0.19}}"

Home position:
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{orientation: {y: 0.15}, position: {x: 0.06, y: 0.0, z: 0.21}}" 

Shutdown position:
ros2 topic pub --once /arm_control/goal_pose geometry_msgs/msg/Pose "{orientation: {y: 0}, position: {x: 0.06, y: 0, z: 0.21}}"


*/
#include <memory>
#include <iostream>
#include <fstream>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <moveit/move_group_interface/move_group_interface.h>

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"

#include "../include/open_manipulator_x_control/bt_subscribe_point_node.hpp"

// offset between position of connection of arm to robot and origin of coordinate system
#define ORIGIN_OFFSET_X 0.08

#define STD_PITCH 0.15 // rad
#define MAX_REACH 0.35 // meters, measured from the arm fix point

class ArmControl
{
    public:
        ArmControl()
        {
            // create ROS node
            node_ = std::make_shared<rclcpp::Node>("ArmControl", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

            RCLCPP_INFO(node_->get_logger(), "Arm Control Node Started!");

            // fixes problems with getting pose from the robot
            node_->set_parameter(rclcpp::Parameter("use_sim_time", true));

            move_group_interface = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, "arm");
    
    
            move_group_interface->startStateMonitor();
            // set orientation tolerance
            move_group_interface->setGoalOrientationTolerance(0.005);
    
            move_group_interface->setPlanningTime(20);
            // move_group_interface->setNumPlanningAttempts(10);
        }

        ~ArmControl()
        {
            RCLCPP_INFO(node_->get_logger(), "Arm Control Node Stopped!");
        }

        /// @brief Move the arm to the home position
        bool move_arm_to_home() 
        {
            move_group_interface->setNamedTarget("home");
            return plan_and_execute();
        }


        /// @brief Move the arm to the desired position
        /// @param goal_point point to move the arm to
        /// @return True if the arm was moved to the desired position
        bool move_arm_to_position(const geometry_msgs::msg::Point goal_point) 
        {
            RCLCPP_INFO(node_->get_logger(), "Received new goal point: x=%.3f, y=%.3f, z=%.3f", goal_point.x, goal_point.y, goal_point.z);

            // auto current_pose = get_current_pose();

            // set the goal pose
            geometry_msgs::msg::Pose goal_pose;
            goal_pose.position = goal_point;

            // calculate the yaw by using arc tan(x/y)
            if (goal_point.y != 0) {
                // calculate the yaw by using arc tan(x/y)
                goal_pose.orientation.z = atan2(goal_point.y, goal_point.x + ORIGIN_OFFSET_X);
            }

            // set pitch to standard pitch 
            goal_pose.orientation.y = STD_PITCH;

            // get Quaternion from rpy positions
            tf2::Quaternion q;
            q.setRPY(
                goal_pose.orientation.x,
                goal_pose.orientation.y,
                goal_pose.orientation.z
            );
            q.normalize();
            goal_pose.orientation = tf2::toMsg(q);

            // set the target pose
            move_group_interface->setPoseTarget(goal_pose);

            
            // print the target pose
            geometry_msgs::msg::PoseStamped pose = move_group_interface->getPoseTarget();
            RCLCPP_INFO(node_->get_logger(), "Target pose: x=%.3f, y=%.3f, z=%.3f,\n ox=%.3f, oy=%.3f, oz=%.3f, ow=%.3f", 
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z, 
                pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w);
            
            // plan and execute the movement
            return plan_and_execute();
            
        }
    private:

        bool plan_and_execute(void) {
            // Create a plan to the pose set in move_group_interface
            auto [success, plan] = [this]{
                moveit::planning_interface::MoveGroupInterface::Plan msg;
                auto const ok = static_cast<bool>(move_group_interface->plan(msg));
                return std::make_pair(ok, msg);
            }();

            // Execute the plan
            if(success) {
                // ask the user to press enter to move the robot
                // if (ask_for_execution) {
                //     RCLCPP_INFO(node_->get_logger(), "Press Enter to move the robot or q to abort...     (enter c to never ask again)");
                //     char input = std::cin.get();
                //     if (input == 'q') {
                //         RCLCPP_INFO(node_->get_logger(), "Aborted!");
                //         return;
                //     }
                //     else if (input == 'c') {
                //         ask_for_execution = false;
                //     }
                // }
                try {
                    move_group_interface->execute(plan);
                } catch (const std::exception &e) {
                    RCLCPP_ERROR(node_->get_logger(), "Exception caught during execution: %s", e.what());
                    return false;
                }
                return true;
            }

            RCLCPP_ERROR(node_->get_logger(), "Planing failed!");
            return false;
        }

        /// return current pose and print it
        geometry_msgs::msg::PoseStamped get_current_pose() {
            // ignore the first
            move_group_interface->startStateMonitor();

            geometry_msgs::msg::PoseStamped current_pose = move_group_interface->getCurrentPose();
            auto current_rpy = move_group_interface->getCurrentRPY();

            RCLCPP_WARN(node_->get_logger(), "Current pose: x=%.3f, y=%.3f, z=%.3f,\n ox=%.3f, oy=%.3f, oz=%.3f, ow=%.3f,\n r=%.3f, p=%.3f, y=%.3f", 
                current_pose.pose.position.x, current_pose.pose.position.y, current_pose.pose.position.z, 
                current_pose.pose.orientation.x, current_pose.pose.orientation.y, current_pose.pose.orientation.z, current_pose.pose.orientation.w, current_rpy[0], current_rpy[1], current_rpy[2]);
            return current_pose;
        }

        bool ask_for_execution = true;

        std::shared_ptr<rclcpp::Node> node_;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface;
};

/// @brief BTArmControlNode, this class will move the OpenManipulator-X to the desired pose
class BTArmControlNode : public BT::ThreadedAction
{
    public:
        BTArmControlNode(const std::string& name, const BT::NodeConfiguration& config)
            : BT::ThreadedAction(name, config)
        {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "BT Arm Control Node Started!");
        }
        ~BTArmControlNode()
        {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "BT Arm Control Node Stopped!");
        }

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<geometry_msgs::msg::Point>("goal_point", "The goal point to move the arm to")
            };
        }

        BT::NodeStatus tick() override
        {
            BT::Expected<geometry_msgs::msg::Point> goal_point = getInput<geometry_msgs::msg::Point>("goal_point");
            if (!goal_point) {
                throw BT::RuntimeError("missing required input [goal_point]: ", goal_point.error());
            }

            // if node is not spinning, start spinning
            if (arm_control == nullptr) {
                arm_control = std::make_shared<ArmControl>();
            }
            
            // move the arm to the goal point
            if (arm_control->move_arm_to_position(goal_point.value()) == false) {
                return BT::NodeStatus::FAILURE;
            }


            return BT::NodeStatus::SUCCESS;
        }
    
    private:
        std::shared_ptr<ArmControl> arm_control;
};

/// @brief BTMoveArmToHomeNode, this class will move the OpenManipulator-X to the home position
class BTMoveArmToHomeNode : public BT::ThreadedAction
{
    public:
        BTMoveArmToHomeNode(const std::string& name)
            : BT::ThreadedAction(name, {})
        {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Move Arm To Home Node Started!");
        }
        ~BTMoveArmToHomeNode()
        {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Move Arm To Home Node Stopped!");
        }

        BT::NodeStatus tick() override
        {
            // if node is not spinning, start spinning
            if (arm_control == nullptr) {
                arm_control = std::make_shared<ArmControl>();
            }
            
            // move the arm to the home position
            if (arm_control->move_arm_to_home() == false) {
                return BT::NodeStatus::FAILURE;
            }

            return BT::NodeStatus::SUCCESS;
        }
    
    private:
        std::shared_ptr<ArmControl> arm_control;
};

/// @brief GripperControl, this class will open and close the gripper
class GripperControl
{
    public:
        GripperControl()
        {
            // create ROS node
            node_ = std::make_shared<rclcpp::Node>("GripperControl", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

            RCLCPP_INFO(node_->get_logger(), "Gripper Control Node Started!");

            move_group_interface = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, "gripper");

        }
        ~GripperControl()
        {
            RCLCPP_INFO(node_->get_logger(), "Gripper Control Node Stopped!");
        }

        /// @brief open the gripper
        /// @return True if the gripper was opened, false for failed planing request
        bool open_gripper() 
        {
            return set_gripper_to("open");
        }

        /// @brief close the gripper
        /// @return True if the gripper was closed, false for failed planing request
        bool close_gripper() 
        {
            return set_gripper_to("close");
        }

    private:

        /// @brief set the gripper to the desired target
        bool set_gripper_to(const std::string& target) 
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

        std::shared_ptr<rclcpp::Node> node_;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface;
};

/// @brief BTGripperOpenNode, this class will open the gripper
class BTGripperOpenNode : public BT::ThreadedAction
{
    public:
        BTGripperOpenNode(const std::string& name)
            : BT::ThreadedAction(name, {})
        {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Gripper Open Node Started!");
        }

        BT::NodeStatus tick() override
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
    
    private:
        std::shared_ptr<GripperControl> gripper_control;
};

/// @brief BTGripperCloseNode, this class will close the gripper
class BTGripperCloseNode : public BT::ThreadedAction
{
    public:
        BTGripperCloseNode(const std::string& name)
            : BT::ThreadedAction(name, {})
        {
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Gripper Close Node Started!");
        }

        BT::NodeStatus tick() override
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
    
    private:
        std::shared_ptr<GripperControl> gripper_control;
};

/// @brief BTCreatePointNode, this class will create a point message
class BTCreatePointNode : public BT::SyncActionNode
{
    public:
        BTCreatePointNode(const std::string& name, const BT::NodeConfiguration& config)
            : BT::SyncActionNode(name, config)
        {
        }

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<float>("x", "The x position of the point"),
                BT::InputPort<float>("y", "The y position of the point"),
                BT::InputPort<float>("z", "The z position of the point"),
                BT::OutputPort<geometry_msgs::msg::Point>("point", "The point that was created")
            };
        }

        BT::NodeStatus tick() override
        {
            BT::Expected<float> x = getInput<float>("x");
            if (!x) {
                throw BT::RuntimeError("missing required input [x]: ", x.error());
            }

            BT::Expected<float> y = getInput<float>("y");
            if (!y) {
                throw BT::RuntimeError("missing required input [y]: ", y.error());
            }

            BT::Expected<float> z = getInput<float>("z");
            if (!z) {
                throw BT::RuntimeError("missing required input [z]: ", z.error());
            }

            // create the point
            geometry_msgs::msg::Point point;
            point.x = x.value();
            point.y = y.value();
            point.z = z.value();

            setOutput<geometry_msgs::msg::Point>("point", point);

            return BT::NodeStatus::SUCCESS;
        }
};

class ArmIsPositionReachable : public BT::ConditionNode
{
    public:
        ArmIsPositionReachable(const std::string& name, const BT::NodeConfiguration& config)
            : BT::ConditionNode(name, config)
        {
        }

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<geometry_msgs::msg::Point>("goal_point", "The goal point to check if it is reachable")
            };
        }

        BT::NodeStatus tick() override
        {
            geometry_msgs::msg::Point goal_point;
            getInput("goal_point", goal_point);

            // calculate the distance to the goal point
            double distance = sqrt(pow(goal_point.x, 2) + pow(goal_point.y, 2));

            // check if the distance is smaller than the max reach
            if (distance > MAX_REACH) {
                RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Goal point is not reachable! Distance to goal point: %.3f", distance);
                return BT::NodeStatus::FAILURE;
            }

            return BT::NodeStatus::SUCCESS;
        }

    private:
        std::shared_ptr<ArmControl> arm_control;
};

/// @brief register nodes
void registerArmControlNodes(BT::BehaviorTreeFactory& factory)
{
    factory.registerNodeType<BTArmControlNode>("MoveArmToPosition");
    factory.registerNodeType<BTMoveArmToHomeNode>("MoveArmToHome");
    factory.registerNodeType<BTGripperOpenNode>("GripperOpen");
    factory.registerNodeType<BTGripperCloseNode>("GripperClose");
    factory.registerNodeType<BTCreatePointNode>("CreatePoint");
    factory.registerNodeType<ArmIsPositionReachable>("ArmIsPositionReachable");
}

// create plugin that can be loaded at run-time
BT_REGISTER_NODES(factory)
{
    registerArmControlNodes(factory);
}


int main(int argc, char ** argv) 
{
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Starting Arm Control Node...");

    rclcpp::init(argc, argv);

    BT::BehaviorTreeFactory factory;

    registerArmControlNodes(factory);
    // register RosTopicSubNode
    auto subscribe_point_node = rclcpp::Node::make_shared("SubscribePoint");
    factory.registerNodeType<BTSubscribePointNode>("SubscribePoint", BT::RosNodeParams(subscribe_point_node));

    // create TreeNode model for Groot and save to file
    std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/open_manipulator_x_control/src/bt_arm_control_models.xml");
    file << BT::writeTreeNodesModelXML(factory);
    file.close();

    auto tree = factory.createTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/move_arm_tree.xml");

    tree.tickWhileRunning();

    return 0;
}
