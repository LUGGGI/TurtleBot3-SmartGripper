#ifndef SENSOR_FUSION_BT_GET_DETECTION_BOXES_SRV_CLIENT_HPP_
#define SENSOR_FUSION_BT_GET_DETECTION_BOXES_SRV_CLIENT_HPP_

#include <behaviortree_ros2/bt_service_node.hpp>
#include "turtlebot_interfaces/srv/detection_boxes.hpp"
#include "turtlebot_interfaces/msg/detection_boxes.hpp"

using namespace turtlebot_interfaces;

/// @brief GetDetectionBoxesClient, this class will call the GetDetectionBoxes service
class GetDetectionBoxesClient : public BT::RosServiceNode<srv::DetectionBoxes>
{
  public:
    GetDetectionBoxesClient(const std::string& name, const BT::NodeConfiguration& config, const BT::RosNodeParams& params)
    : BT::RosServiceNode<srv::DetectionBoxes>(name, config, params)
    {}

    static BT::PortsList providedPorts()
    {
      return { providedBasicPorts({
          BT::OutputPort<msg::DetectionBoxes>("detection_boxes", "The received detection boxes") 
        })};
    }

    bool setRequest(Request::SharedPtr& request) override;

    BT::NodeStatus onResponseReceived(const Response::SharedPtr& response) override;

    BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override;
};

#endif  // SENSOR_FUSION_BT_GET_DETECTION_BOXES_SRV_CLIENT_HPP_
