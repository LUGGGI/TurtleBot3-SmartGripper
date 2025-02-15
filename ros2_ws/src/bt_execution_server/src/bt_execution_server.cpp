#include <cstdio>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"
#include "behaviortree_ros2/tree_execution_server.hpp"
#include "behaviortree_ros2/plugins.hpp"


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;

  auto publish_point_node = rclcpp::Node::make_shared("PublishPoint");
  BT::RosNodeParams ros_node_params(publish_point_node);

  std::string plugin_path = "/home/ros/TurtleBot/ros2_ws/install/scan2position/share/scan2position/bt_plugins/libscan2position_dyn.so";

  // RegisterRosNode(factory, plugin_path, ros_node_params);

  factory.registerFromPlugin(plugin_path);

  factory.registerBehaviorTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/my_tree.xml");
  auto tree = factory.createTree("MainTree");

  tree.tickWhileRunning();

  return 0;
}
