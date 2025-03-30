#include <memory>
#include <string>
#include <chrono>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/point.hpp>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "behaviortree_cpp/loggers/bt_file_logger_v2.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "behaviortree_cpp/loggers/bt_minitrace_logger.h"
#include "behaviortree_ros2/tree_execution_server.hpp"
#include "behaviortree_ros2/plugins.hpp"

class RosBTNode
{
  public:
    /// @brief Construct a new RosBTNode object
    /// @param path path to the plugin
    /// @param name name of the node
    RosBTNode(const std::string& path, const std::string& name)
    {
      this->path = path;
      node_ = rclcpp::Node::make_shared(name);
      params.nh = node_;
    }
    /// @brief Construct a new RosBTNode object with server timeout
    /// @param path path to the plugin
    /// @param name name of the node
    /// @param service_timeout_sec service timeout in seconds
    RosBTNode(const std::string& path, const std::string& name, const int wait_for_server_timeout_sec) : RosBTNode(path, name)
    {
      params.wait_for_server_timeout = std::chrono::seconds(wait_for_server_timeout_sec);
    }
    /// @brief Construct a new RosBTNode object with server and service timeout
    /// @param path path to the plugin
    /// @param name name of the node
    /// @param service_timeout_sec service timeout in seconds
    /// @param wait_for_server_timeout_sec wait for server timeout in seconds
    RosBTNode(const std::string& path, const std::string& name, const int service_timeout_sec, const int wait_for_server_timeout_sec) : RosBTNode(path, name)
    {
      params.server_timeout = std::chrono::seconds(service_timeout_sec);
      params.wait_for_server_timeout = std::chrono::seconds(wait_for_server_timeout_sec);
    }

    std::string path;
    BT::RosNodeParams params;
    rclcpp::Node::SharedPtr node_;
};

// Template specialization to converts a string to geometry_msgs::msg::Point
namespace BT
{

    template <> inline geometry_msgs::msg::Point convertFromString(StringView str)
    {
        // We expect real numbers separated by semicolons
        auto parts = splitString(str, ';');
        if (parts.size() != 3)
        {
            throw RuntimeError("invalid input, expected 3 values: x;y;z");
        }
        else
        {
            geometry_msgs::msg::Point output;
            output.x     = convertFromString<double>(parts[0]);
            output.y     = convertFromString<double>(parts[1]);
            output.z     = convertFromString<double>(parts[2]);
            return output;
        }
    }
} // end namespace BT


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;

  // get workspace root directory
  std::string ws_root_dir = ament_index_cpp::get_package_share_directory("bt_execution_server");
  ws_root_dir = ws_root_dir.substr(0, ws_root_dir.find("install"));

  // get path to tree
  std::string tree_path = ws_root_dir + "src/behavior_trees/my_tree.xml";
  if (argc < 2) {
    RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "No tree_path provided using default; (write it in "" after ros2 run bt_execution_server bt_execution_server)");
  }
  else {
    // check if first character is a quote
    if (argv[1][0] == '"') {
      tree_path = argv[1];
    }
  }
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Executing Behavior Tree from file: %s", tree_path.c_str());

  // get path to plugins and tree
  std::string scan2position_plugins_path = ws_root_dir + "install/scan2position/share/scan2position/bt_plugins/";
  std::string arm_control_plugins_path = ws_root_dir + "install/open_manipulator_x_control/share/open_manipulator_x_control/bt_plugins/";
  std::string sensor_fusion_plugins_path = ws_root_dir + "install/sensor_fusion/share/sensor_fusion/bt_plugins/";


  // register ROS nodes
  RosBTNode ros_bt_nodes[] = {
    RosBTNode(
      scan2position_plugins_path + "libscan2position_plugin.so", 
      "Scan2Position"),
    RosBTNode(
      scan2position_plugins_path + "libbt_publish_point_node_plugin.so", 
      "PublishPoint"),
    RosBTNode(
      arm_control_plugins_path + "libopen_manipulator_x_control_plugin.so",
      "ArmControl"),
    RosBTNode(
      arm_control_plugins_path + "libgripper_control_plugin.so",
      "GripperControl"),
    RosBTNode(
      arm_control_plugins_path + "libbt_subscribe_point_node_plugin.so", 
      "SubscribePoint"),
    RosBTNode(
      sensor_fusion_plugins_path + "libsensor_fusion_plugin.so",
      "SensorFusion"),
    RosBTNode(
      sensor_fusion_plugins_path + "libbt_get_detection_boxes_srv_client_plugin.so", 
      "GetDetectionBoxes", 10),
    RosBTNode(
      ws_root_dir + "install/navigation_ctrl/share/navigation_ctrl/bt_plugins/libnavigation_ctrl_plugin.so",
      "NavigationCtrl", 10),
    RosBTNode(
      ws_root_dir + "install/logger_bt/share/logger_bt/bt_plugins/liblogger_bt_plugin.so",
      "LoggerBt")
  };

  for (auto& ros_bt_node : ros_bt_nodes)
  {
    RCLCPP_DEBUG(rclcpp::get_logger("rclcpp"), "Registering ROS node: %s", ros_bt_node.node_->get_name());
    RegisterRosNode(factory, ros_bt_node.path, ros_bt_node.params);
  }
  
  // load behavior tree from file
  auto tree = factory.createTreeFromFile(tree_path);

  // create logger
  const unsigned port = 1667;
  BT::Groot2Publisher publisher(tree, port);
  // BT::FileLogger2 file_logger2(tree, "bt_trace.btlog");
  BT::StdCoutLogger cout_logger(tree);
  BT::MinitraceLogger minitrace_logger(tree, "minitrace.json");

  tree.tickWhileRunning();

  return 0;
}
