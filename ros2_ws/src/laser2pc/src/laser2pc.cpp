#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "laser_geometry/laser_geometry.hpp"
// #include "sensor_msgs/msg/point_cloud.hpp"
// #include "tf2_ros/transform_broadcaster.h"
// #include "tf2_ros/transform_listener.h"
// #include "tf2_ros/buffer.h"


using namespace std::chrono_literals;
using std::placeholders::_1;

#define MAX_PRODUCT_DETECTION_DISTANCE_X 0.5
#define MAX_PRODUCT_DETECTION_DISTANCE_Y 0.2
#define PRODUCT_CHECK_THRESHOLD_OUTSIDE 0.1
#define PRODUCT_CHECK_THRESHOLD_INSIDE 0.02
#define MIN_PRODUCT_SIZE 2
#define MAX_PRODUCT_SIZE 8
#define ANGLE_THRESHOLD 55 * M_PI / 180
// TODO: replace with transform from base_link to laser
#define X_OFFSET -0.024
#define Y_OFFSET -0.01


class MinimalPublisher : public rclcpp::Node 
{
    public:
        MinimalPublisher(): Node("minimal_publisher"), count_(0)
        {
            // publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("laser_pointcloud", 10);
            //*****************subscriber for simulation (gazebo):

            //subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::QoS(rclcpp::SystemDefaultsQoS()), std::bind(&MinimalPublisher::scanCallback, this, _1));
            //this->set_parameter(rclcpp::Parameter("use_sim_time", true));
            
            //*****************subscriber for real life scanner:
            
            subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "/scan", 
                rclcpp::QoS(rclcpp::SystemDefaultsQoS()), 
                std::bind(&MinimalPublisher::scanCallback, 
                this, _1));
            RCLCPP_INFO(this->get_logger(), "Minimal Publisher Started!");
        }


    private:
        void scanCallback (const sensor_msgs::msg::LaserScan::SharedPtr scan_in) 
        {
            
            // sensor_msgs::msg::PointCloud2 cloud;

            // // project the laser scan to a point cloud
            // projector_.transformLaserScanToPointCloud("laser", *scan_in, cloud, buffer_);

            // cloud.data.


            // clock_ =  this->get_clock();
            // tf2_ros::Buffer buffer_(clock_);
            // listener_ = std::make_shared<tf2_ros::TransformListener>(buffer_);

            // rclcpp::Rate rate(20.0);

            // std::string transform_error;
            //  if(!buffer_.canTransform("laser", "base_link",
            //          tf2_ros::fromMsg(scan_in->header.stamp) + tf2::durationFromSec(scan_in->ranges.size()*scan_in->time_increment),
            //          tf2::durationFromSec(1.0), &transform_error)){
            //if(buffer_.canTransform("laser", "base_link", tf2::TimePoint(), &transform_error)){
            //    //RCLCPP_INFO(this->get_logger(), "waiting");
            //    rate.sleep();
            //}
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
            for (size_t i=0; i<x_coordinates.size(); i++) {
                if (i < x_coordinates.size()-x_coordinates_begin.size()) {
                    RCLCPP_DEBUG(this->get_logger(), "x[%3ld](%2ld): %.4f, %.4f", 
                        valid_points_count-(x_coordinates.size()-x_coordinates_begin.size())+i, i, x_coordinates[i], y_coordinates[i]);
                }
                else {
                    RCLCPP_DEBUG(this->get_logger(), "x[%3ld](%2ld): %.4f, %.4f",
                        i-(x_coordinates.size()-x_coordinates_begin.size()), i, x_coordinates[i], y_coordinates[i]);
                }
            }


            for (size_t i=0; i<x_coordinates.size()-MAX_PRODUCT_SIZE; i++) {
                
                // check for edge by seeing if the next point is closer than the current point including a threshold
                if (
                    x_coordinates[i+1] > MAX_PRODUCT_DETECTION_DISTANCE_X || 
                    abs(y_coordinates[i+1]) > MAX_PRODUCT_DETECTION_DISTANCE_Y ||
                    !(x_coordinates[i+1] < x_coordinates[i] - PRODUCT_CHECK_THRESHOLD_OUTSIDE)) {
                    continue;
                }
                RCLCPP_DEBUG(this->get_logger(), "Found first edge at point %3ld: (%.4f > %.4f)", i+1, x_coordinates[i], x_coordinates[i+1]);

                // check if the next points are within the threshold to be part of the product
                int found_second_edge_at = -1;
                for (size_t j=1; j<MAX_PRODUCT_SIZE; j++) {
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
                if (found_second_edge_at < MIN_PRODUCT_SIZE) {
                    // not enough points were found
                    RCLCPP_DEBUG(this->get_logger(), "Not enough points found");
                    continue;
                }

                // calculate the x position of front of the product (smallest x value)
                double front_x = 10.0;
                for (int j=0; j<=found_second_edge_at; j++) {
                    if (x_coordinates[i+1+j] < front_x) {
                        front_x = x_coordinates[i+1+j];
                    }
                }

                // calculate the y position of the product center
                double center_y = (y_coordinates[i+1] + y_coordinates[i+found_second_edge_at]) / 2;
                RCLCPP_WARN(this->get_logger(), "Product detected at point: %.4f, %.4f; between y (%.4f, %.4f)", front_x, center_y, y_coordinates[i+1], y_coordinates[i+found_second_edge_at]);

                // skip the points that are part of the product
                i += found_second_edge_at;

            }

            // sensor_msgs::msg::PointCloud2 cloud;
            
            // //projector_.transformLaserScanToPointCloud("laser", *scan_in, cloud, buffer_);
            // projector_.projectLaser(*scan_in, cloud);
            //cloud.header.frame_id = "laser";
            // rclcpp::Time t = rclcpp::Node::now();
            
            
            // cloud.header.stamp = scan_in->header.stamp;
            // publisher_->publish(cloud);
        }

        // rclcpp::TimerBase::SharedPtr timer_;
        // rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
        // laser_geometry::LaserProjection projector_;
        // std::shared_ptr<tf2_ros::Buffer> buffer_;
        // std::shared_ptr<tf2_ros::TransformListener> listener_;
        size_t count_;
        // rclcpp::Clock::SharedPtr clock_;
        // // create transform listener
        // tf2_ros::Buffer buffer_{clock_};
    

};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MinimalPublisher>());
    rclcpp::shutdown();
    return 0;
}