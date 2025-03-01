#include <memory>
#include <vector>
#include <array>
#include <fstream>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/point.hpp"

#include "turtlebot_interfaces/msg/product_positions.hpp"

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"

#include "../include/scan2position/bt_publish_point_node.hpp"

#define MAX_PRODUCT_DETECTION_DISTANCE_X 0.5
#define MAX_PRODUCT_DETECTION_DISTANCE_Y 0.2
#define PRODUCT_CHECK_THRESHOLD_OUTSIDE 0.05
#define PRODUCT_CHECK_THRESHOLD_INSIDE 0.02
#define MIN_PRODUCT_DETECTION_POINTS 2
#define MAX_PRODUCT_DETECTION_POINTS 8
#define ANGLE_THRESHOLD 55 * M_PI / 180
// TODO: replace with transform from base_link to scan_link
#define X_OFFSET -0.024
#define Y_OFFSET -0.01

#define PRODUCT_DIAMETER 0.025

/// @brief ProductPosition, this class will hold the position of a detected product
class ProductPosition {
    public:
        ProductPosition(float x, float y): x(x), y(y) {}
        float x;
        float y;
};

/// @brief Scan2Position, this class will record the positions of the detected products
/// \param number_of_samples (size_t) the number of samples to record before shutting down
class Scan2Position : public rclcpp::Node 
{
    public:
        Scan2Position(size_t number_of_samples): Node("scan_2_position"), max_number_of_samples_(number_of_samples) 
        {
            // subscribe to the scan topic
            subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "/scan", 
                rclcpp::QoS(rclcpp::SystemDefaultsQoS()), 
                std::bind(&Scan2Position::scanCallback, 
                this, std::placeholders::_1));

            spin_future = spin_promise.get_future();
            RCLCPP_DEBUG(this->get_logger(), "Scan2Position Started!");
        }
        // ~Scan2Position() {
        //     RCLCPP_INFO(this->get_logger(), "Scan2Position Shutting down!");
        // }

        /// return products positions
        std::vector<std::vector<ProductPosition>> getProductsPositions() {
            return products_positions;
        }
        
        /// create a point message from the x and y position
        geometry_msgs::msg::Point createPoint(float x, float y, float z) {
            geometry_msgs::msg::Point point;
            point.x = x;
            point.y = y;
            point.z = z;
            return point;
        }

        std::future<void> spin_future;


    private:
        /// Callback for the laser scan topic
        void scanCallback (const sensor_msgs::msg::LaserScan::SharedPtr scan_in) 
        {

            float const angle_min = scan_in->angle_min;
            float const angle_max = scan_in->angle_max;
            float const angle_increment = scan_in->angle_increment;

            RCLCPP_DEBUG(this->get_logger(), "angle_min: %f;", angle_min);
            RCLCPP_DEBUG(this->get_logger(), "angle_max: %f;", angle_max);
            RCLCPP_DEBUG(this->get_logger(), "angle_increment: %f;", angle_increment);

            std::vector<float> x_coordinates;
            std::vector<float> y_coordinates;

            std::vector<float> x_coordinates_begin;
            std::vector<float> y_coordinates_begin;
            
            /// for debug printing purposes
            int valid_points_count = 0;
            

            // copy the coordinates of the laser scan into a vector
            for (size_t i=0; i<scan_in->ranges.size(); ++i) {
                // skip nan values
                if (std::isnan(scan_in->ranges[i])){
                    continue;
                }
                if (angle_min + i*angle_increment < ANGLE_THRESHOLD) {
                    // copy the first 35° into a separate vector
                    x_coordinates_begin.push_back(scan_in->ranges[i]*cos(angle_min + i*angle_increment) + X_OFFSET);
                    y_coordinates_begin.push_back(scan_in->ranges[i]*sin(angle_min + i*angle_increment) + Y_OFFSET);
                }
                else if (angle_min + i*angle_increment > angle_max - ANGLE_THRESHOLD) {
                    // copy the last 35° into the begining of the vector
                    x_coordinates.push_back(scan_in->ranges[i]*cos(angle_min + i*angle_increment) + X_OFFSET);
                    y_coordinates.push_back(scan_in->ranges[i]*sin(angle_min + i*angle_increment) + Y_OFFSET);
                }
                ++valid_points_count;
            }
            // copy the coordinates first 35° to the end of the vector, this way the product can be detected in the middle (between first and last values)
            x_coordinates.insert(x_coordinates.end(), x_coordinates_begin.begin(), x_coordinates_begin.end());
            y_coordinates.insert(y_coordinates.end(), y_coordinates_begin.begin(), y_coordinates_begin.end());
            
            // print the coordinates
            // for (size_t i=0; i<x_coordinates.size(); i++) {
            //     if (i < x_coordinates.size()-x_coordinates_begin.size()) {
            //         RCLCPP_DEBUG(this->get_logger(), "x[%3ld](%2ld): %.4f, %.4f", 
            //             valid_points_count-(x_coordinates.size()-x_coordinates_begin.size())+i, i, x_coordinates[i], y_coordinates[i]);
            //     }
            //     else {
            //         RCLCPP_DEBUG(this->get_logger(), "x[%3ld](%2ld): %.4f, %.4f",
            //             i-(x_coordinates.size()-x_coordinates_begin.size()), i, x_coordinates[i], y_coordinates[i]);
            //     }
            // }

            /// number of products detected this callback
            unsigned int number_of_products_detected = 0;
            
            // iterate over the coordinates
            for (size_t i=0; i<x_coordinates.size()-MAX_PRODUCT_DETECTION_POINTS; i++) {
                
                // skip coordinate if it is too far away or if no edge was found
                if (
                    x_coordinates[i+1] > MAX_PRODUCT_DETECTION_DISTANCE_X || 
                    abs(y_coordinates[i+1]) > MAX_PRODUCT_DETECTION_DISTANCE_Y ||
                    !(x_coordinates[i+1] < x_coordinates[i] - PRODUCT_CHECK_THRESHOLD_OUTSIDE)) {
                    continue;
                }
                RCLCPP_DEBUG(this->get_logger(), "Found first edge at point %3ld: (%.4f > %.4f)", i+1, x_coordinates[i], x_coordinates[i+1]);

                // check if the next points are within the threshold to be part of the product
                int found_second_edge_at = -1;
                for (size_t j=1; j<MAX_PRODUCT_DETECTION_POINTS; j++) {
                    // check for second edge
                    if (x_coordinates[i+1+j] > x_coordinates[i+1] + PRODUCT_CHECK_THRESHOLD_INSIDE) {
                        // to reduce wrong detections also check if the next point is further away to not be part of a product
                        if (found_second_edge_at == (int) j-1) {
                            // the previous point was a valid edge
                            break;
                        }
                        // found a point thats further away than the point of the first edge pluse a threshold
                        RCLCPP_DEBUG(this->get_logger(), "Found second edge at point %3ld: (%.4f < %.4f)", i+1+j, x_coordinates[i+1], x_coordinates[i+1+j]);
                        found_second_edge_at = j;
                    }
                    else if (x_coordinates[i+1+j] < x_coordinates[i+1] - PRODUCT_CHECK_THRESHOLD_INSIDE) {
                        // found a point thats closer than the point of the first edge minus a threshold
                        // This means the first edge was not a product
                        RCLCPP_DEBUG(this->get_logger(), "Found even closer edge at %3ld: (%.4f > %.4f)", i+1+j, x_coordinates[i+1], x_coordinates[i+1+j]);
                        break;
                    }
                    
                }
                if (found_second_edge_at == -1) {
                    // no second edge was found
                    RCLCPP_DEBUG(this->get_logger(), "No second edge found");
                    continue;
                }

                // check if enough points are within the threshold to be part of the product
                if (found_second_edge_at < MIN_PRODUCT_DETECTION_POINTS) {
                    // not enough points were found
                    RCLCPP_DEBUG(this->get_logger(), "Not enough points found");
                    continue;
                }

                float position_x = 10.0;
                // calculate the x position of front of the product (smallest x value)
                for (int j=0; j<=found_second_edge_at; j++) {
                    if (x_coordinates[i+1+j] < position_x) {
                        position_x = x_coordinates[i+1+j];
                    }
                }
                // get center x position
                position_x += PRODUCT_DIAMETER / 2;

                // calculate the y position of the product center
                float position_y = (y_coordinates[i+1] + y_coordinates[i+found_second_edge_at]) / 2;

                if (number_of_products_detected >= products_positions.size()) {
                    products_positions.push_back(std::vector<ProductPosition>());
                }
                products_positions[number_of_products_detected].push_back(ProductPosition(position_x, position_y));
                RCLCPP_DEBUG(this->get_logger(), "[%ld] Product %d detected at point: %.4f, %.4f; between y (%.4f, %.4f)", current_number_of_samples, number_of_products_detected+1, position_x, position_y, y_coordinates[i+1], y_coordinates[i+found_second_edge_at]);

                // skip the points that are part of the product
                i += found_second_edge_at-1;
                ++number_of_products_detected;
            }
            if (current_number_of_samples >= max_number_of_samples_) {
                // stop this node
                spin_promise.set_value();
                return;
            }
            ++current_number_of_samples;
        }

        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
        size_t max_number_of_samples_;
        size_t current_number_of_samples = 0;

        std::vector<std::vector<ProductPosition>> products_positions;
        std::promise<void> spin_promise;
    
};

/// @brief Scan2PositionBTNode, this class will record the positions of the detected products and return the median position
class Scan2PositionBTNode : public BT::SyncActionNode
{
    public:
        Scan2PositionBTNode(const std::string& name, const BT::NodeConfiguration& config)
            : BT::SyncActionNode(name, config)
        {
        }

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<size_t>("number_of_samples", "The number of samples to process before returning their median"),
                BT::InputPort<float>("detection_height", "The value of z where the products are detected"),
                BT::OutputPort<turtlebot_interfaces::msg::ProductPositions>("product_positions", "The median position of the detected products")
            };
        }

        BT::NodeStatus tick() override
        {
            BT::Expected<size_t> number_of_samples = getInput<size_t>("number_of_samples");
            if (!number_of_samples) {
                throw BT::RuntimeError("missing required input [number_of_samples]: ", number_of_samples.error());
            }

            // if node is not spinning, start spinning
            if (node_ == nullptr) {
                // rclcpp::init(0, nullptr);
                node_ = std::make_shared<Scan2Position>(number_of_samples.value());
                rclcpp::spin_until_future_complete(node_, node_->spin_future);
            }
            
            // if (node_->getXPositions().size() < number_of_samples.value()) {
            //     return BT::NodeStatus::RUNNING;
            // }

            // get the detection height
            BT::Expected<float> detection_height = getInput<float>("detection_height");
            if (!detection_height) {
                throw BT::RuntimeError("missing required input [detection_height]: ", detection_height.error());
            }
            
            // get the positions of the detected products
            std::vector<std::vector<ProductPosition>> products_positions = node_->getProductsPositions();
            
            auto position_msg = turtlebot_interfaces::msg::ProductPositions();

            unsigned int product_number = 0;
            // get the separate product positions
            for (std::vector<ProductPosition>& product_positions : products_positions) {
                // sort the positions by x
                std::sort(product_positions.begin(), product_positions.end(), [](ProductPosition a, ProductPosition b) {
                    return a.x < b.x;
                });
                // get median product position index
                int median_index = product_positions.size() / 2;

                auto median_product_position = geometry_msgs::msg::Point();
                median_product_position.x = product_positions[median_index].x;
                median_product_position.y = product_positions[median_index].y;
                median_product_position.z = detection_height.value();
                position_msg.positions.push_back(median_product_position);
                
                ++product_number;
                RCLCPP_INFO(node_->get_logger(), "Product %d position: %.4f, %.4f, %.4f", product_number, median_product_position.x, median_product_position.y, median_product_position.z);
            }
            position_msg.num_positions = product_number;
            
            setOutput<turtlebot_interfaces::msg::ProductPositions>("product_positions", position_msg);

            node_ = nullptr;
            
            return BT::NodeStatus::SUCCESS;
        }

    private:
        std::shared_ptr<Scan2Position> node_;
};

// create plugin that can be loaded at run-time
BT_REGISTER_NODES(factory)
{
    factory.registerNodeType<Scan2PositionBTNode>("Scan2Position");
}


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    // run without behavior tree
    // rclcpp::spin(std::make_shared<Scan2Position>(10));


    BT::BehaviorTreeFactory factory;

    

    factory.registerNodeType<Scan2PositionBTNode>("Scan2Position");
    // register RosTopicPubNode
    auto publish_point_node = rclcpp::Node::make_shared("PublishPoint");
    factory.registerNodeType<BTPublishPointNode>("PublishPoint", BT::RosNodeParams(publish_point_node));

    // create TreeNode model for Groot and save to file
    std::ofstream file("/home/ros/TurtleBot/ros2_ws/src/scan2position/src/bt_scan2position_models.xml");
    file << BT::writeTreeNodesModelXML(factory);
    file.close();


    factory.registerBehaviorTreeFromFile("/home/ros/TurtleBot/ros2_ws/src/behavior_trees/scan2position_tree.xml");
    auto tree = factory.createTree("MainTree");

    tree.tickWhileRunning();

    return 0;
}
