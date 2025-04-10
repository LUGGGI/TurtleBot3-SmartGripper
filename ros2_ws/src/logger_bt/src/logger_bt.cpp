#include <fstream>

#include "rclcpp/rclcpp.hpp"

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"

#include "behaviortree_ros2/plugins.hpp"


class PortLogger : public BT::SyncActionNode
{
  public:
    PortLogger(const std::string & name, const BT::NodeConfiguration & config, const BT::RosNodeParams& params)
    : BT::SyncActionNode(name, config), node_(params.nh)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::InputPort("message", "The message to log"),
      };
    }

    BT::NodeStatus tick() override
    {
      std::string message;
      auto expected = getInput<std::string>("message");

      if (!expected)
      {
        RCLCPP_WARN(node_->get_logger(), "Message not provided");
        message = config().blackboard->template get<std::string>("message");
      }
      else
      {
        message = expected.value();
      }
      
      RCLCPP_INFO(node_->get_logger(), "Message: %s", message.c_str());
      return BT::NodeStatus::SUCCESS;
    }
  
  private:
    rclcpp::Node::SharedPtr node_;
};

// create plugin that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<PortLogger>("PortLogger", params);
}

// behavior tree
static const char* xml_text = R"(

<root BTCPP_format="4" >
    <BehaviorTree ID="MainTree">
      <PortLogger message="Hello, World!" />
    </BehaviorTree>
</root>
)";


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  BT::BehaviorTreeFactory factory;

  auto logger_node = rclcpp::Node::make_shared("logger_bt");
  BT::RosNodeParams params(logger_node);
  factory.registerNodeType<PortLogger>("PortLogger", params);

  // create TreeNode model for Groot and save to file
  std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/logger_bt/src/bt_logger_models.xml");
  file << BT::writeTreeNodesModelXML(factory);
  file.close();

  auto tree = factory.createTreeFromText(xml_text);

  tree.tickWhileRunning();

  return 0;
}
