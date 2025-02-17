#include <memory>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "rclcpp/rclcpp.hpp"

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"
#include "behaviortree_ros2/tree_execution_server.hpp"
#include "behaviortree_ros2/plugins.hpp"


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;

  // get workspace root directory
  std::string ws_root_dir = ament_index_cpp::get_package_share_directory("bt_execution_server");
  ws_root_dir = ws_root_dir.substr(0, ws_root_dir.find("install"));
  // get path to plugins and tree
  std::string scan2position_plugins_path = ws_root_dir + "install/scan2position/share/scan2position/bt_plugins/";
  std::string arm_control_plugins_path = ws_root_dir + "install/open_manipulator_x_control/share/open_manipulator_x_control/bt_plugins/";
  std::string tree_path = ws_root_dir + "src/behavior_trees/my_tree.xml";
  
  // register ROS BT nodes
  auto publish_point_node = rclcpp::Node::make_shared("PublishPoint");
  // BT::RosNodeParams ros_node_params(publish_point_node);
  RegisterRosNode(factory, scan2position_plugins_path + "libbt_publish_point_node_plugin.so", BT::RosNodeParams(publish_point_node));
  auto subscribe_point_node = rclcpp::Node::make_shared("SubscribePoint");
  // BT::RosNodeParams ros_node_params(publish_point_node);
  RegisterRosNode(factory, arm_control_plugins_path + "libbt_subscribe_point_node_plugin.so", BT::RosNodeParams(subscribe_point_node));
  
  // register custom BT nodes
  factory.registerFromPlugin(scan2position_plugins_path + "libscan2position_plugin.so");
  factory.registerFromPlugin(arm_control_plugins_path + "libopen_manipulator_x_control_plugin.so");
  
  // register Tree
  // factory.registerBehaviorTreeFromFile(tree_path);
  // auto tree = factory.createTree("MainTree");
  auto tree = factory.createTreeFromFile(tree_path);

  tree.tickWhileRunning();

  return 0;
}
