#include "../include/sensor_fusion/bt_get_detection_boxes_srv_client.hpp"
#include "behaviortree_ros2/plugins.hpp"

bool GetDetectionBoxesClient::setRequest(Request::SharedPtr& request)
{
  // Populate the request here if needed
  request->structure_needs_at_least_one_member = true;
  return true;
}

BT::NodeStatus GetDetectionBoxesClient::onResponseReceived(const Response::SharedPtr& response)
{
  if (response != nullptr)
  {
    auto detection_boxes = msg::DetectionBoxes();
    detection_boxes.num_boxes = response->num_boxes;
    detection_boxes.boxes = response->boxes;
    for (auto box : detection_boxes.boxes)
    {
      RCLCPP_INFO(logger(), "Received detection box: %s at x: %.0f, y: %.0f, confidence: %.2f", box.name.c_str(), box.x_position, box.y_position, box.confidence);
    }
    if (detection_boxes.num_boxes == 0)
    {
      RCLCPP_WARN(logger(), "No detection boxes received!");
    }
    setOutput("detection_boxes", detection_boxes);
    return BT::NodeStatus::SUCCESS;
  }
  else
  {
    return BT::NodeStatus::FAILURE;
  }
}

BT::NodeStatus GetDetectionBoxesClient::onFailure(BT::ServiceNodeErrorCode error)
{
  RCLCPP_ERROR(logger(), "GetDetectionBoxes service failed with error code %d", error);
  return BT::NodeStatus::FAILURE;
}
// create plugin that can be loaded at run-time
BT_REGISTER_ROS_NODES(factory, params)
{
    factory.registerNodeType<GetDetectionBoxesClient>("DetectionBoxesClient", params);
}