#include <cstdio>
#include <fstream>

#include "behaviortree_cpp/decorator_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"


class RetryNode : public BT::DecoratorNode
{
public:
  RetryNode(const std::string& name, const BT::NodeConfiguration& config)
    : BT::DecoratorNode(name, config) {

      printf("bt_custom_decorator package\n");
    }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<unsigned>("num_attempts") };
  }

  BT::NodeStatus tick() override
  {
    setStatus(BT::NodeStatus::RUNNING);
    return child_node_->executeTick();
  }

  static BT::NodeStatus tick_function(BT::NodeStatus child_status, BT::TreeNode& self)
  {
    unsigned num_attempts;
    if (!self.getInput("num_attempts", num_attempts))
    {
      throw BT::RuntimeError("Missing parameter [num_attempts] in RetryNode");
    }

    if (child_status == BT::NodeStatus::SUCCESS)
    {
      return BT::NodeStatus::SUCCESS;
    }
    else if (child_status == BT::NodeStatus::FAILURE && num_attempts > 0)
    {
      num_attempts--;
      return BT::NodeStatus::RUNNING;
    }
    else
    {
      return BT::NodeStatus::FAILURE;
    }
  }

  private:
    unsigned num_attempts_;
};

BT_REGISTER_NODES(factory)
{
  factory.registerSimpleDecorator("RetryWithDelay", RetryNode::tick_function, BT::PortsList{BT::InputPort<size_t>("num_attempts", "Number of attempts")});
}


int main(int argc, char ** argv)
{
  (void) argc;
  (void) argv;

  BT::BehaviorTreeFactory factory;


  factory.registerSimpleDecorator("RetryWithDelay", RetryNode::tick_function, BT::PortsList{BT::InputPort<size_t>("num_attempts", "Number of attempts")});

  // create TreeNode model for Groot and save to file
  std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/bt_custom_decorator/src/bt_custom_decorator_models.xml");
  file << BT::writeTreeNodesModelXML(factory);
  file.close();

  auto tree = factory.createTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/decorator_tree.xml");

  tree.tickWhileRunning();


  printf("hello world bt_custom_decorator package\n");
  return 0;
}
