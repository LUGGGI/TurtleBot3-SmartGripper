#include <iostream>
#include <iomanip>
#include <chrono>
#include <functional>
#include <memory>
#include <utility>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud.hpp"
#include "laser_geometry/laser_geometry.hpp"
// #include "tf2_ros/transform_broadcaster.h"
// #include "tf2_ros/transform_listener.h"
// #include "tf2_ros/buffer.h"


using namespace std::chrono_literals;
using std::placeholders::_1;

#define PRODUCT_CHECK_BUFFER_SIZE 8
#define PRODUCT_CHECK_THRESHOLD_OUTSIDE 0.1
#define PRODUCT_CHECK_THRESHOLD_INSIDE 0.03
#define PRODUCT_SIZE 2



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

        }


    private:
        void scanCallback (const sensor_msgs::msg::LaserScan::SharedPtr scan_in) 
        {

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
            double const angle_min = scan_in->angle_min;
            double const angle_increment = scan_in->angle_increment;

            RCLCPP_DEBUG(this->get_logger(), "angle_min: %f;", angle_min);
            RCLCPP_DEBUG(this->get_logger(), "angle_increment: %f;", angle_increment);


            double check_for_product[2][PRODUCT_CHECK_BUFFER_SIZE] = {};
            

            int check_for_product_index = 1;

            for (size_t i1=0; i1<scan_in->ranges.size()+PRODUCT_CHECK_BUFFER_SIZE && i1 < 20; i1++) {
                int i = i1;
                if (i1 >= scan_in->ranges.size()) {
                    i = i1 - scan_in->ranges.size();
                }
                    
                // skip nan values
                if (std::isnan(scan_in->ranges[i])){
                    continue;
                }

                double angle = angle_min + i*angle_increment;

                double x = scan_in->ranges[i]*cos(angle);
                double y = scan_in->ranges[i]*sin(angle);
                RCLCPP_DEBUG(this->get_logger(), "point: %3d: angle: %.4f, coord:  %.4f, %.4f;", i, angle, x, y);

                check_for_product[0][check_for_product_index] = x;
                check_for_product[1][check_for_product_index] = y;

                int found_first_edge_at = 0;
                int found_second_edge_at = 0;

                // print check_for_product
                for (int i=0; i<2; i++) {
                    for (int j=0; j<PRODUCT_CHECK_BUFFER_SIZE; j++) {
                        RCLCPP_DEBUG(this->get_logger(), "    check_for_product[%d][%d]: %.4f", i, j, check_for_product[i][j]);
                    }
                }

                for (int j=1; j<PRODUCT_CHECK_BUFFER_SIZE; j++) {
                    // skip if value is still the initial value 0
                    if (check_for_product[0][j] == 0) continue;

                    // check for edge by seeing if the current point is closer than the previous point including a threshold
                    if (check_for_product[0][j] < check_for_product[0][j-1] - PRODUCT_CHECK_THRESHOLD_OUTSIDE) {
                        found_first_edge_at = j;
                        RCLCPP_INFO(this->get_logger(), "Found first edge at point %3d [%d]: (%.4f > %.4f)", i, j, check_for_product[0][j-1], check_for_product[0][j]);

                        // increment the index for check_for_product
                        ++check_for_product_index;
                        continue;
                    }
                    if (found_first_edge_at && j <= found_first_edge_at+PRODUCT_SIZE) {
                        // check if the edge is part of a product by checking if the next points are within the threshold
                        RCLCPP_INFO(this->get_logger(), "Checking for continued product at point %3d", i);
                        if (check_for_product[0][j] > check_for_product[0][j-1] + PRODUCT_CHECK_THRESHOLD_INSIDE || check_for_product[0][j] < check_for_product[0][j-1] - PRODUCT_CHECK_THRESHOLD_INSIDE) {
                            // detected edge was not a product
                            RCLCPP_INFO(this->get_logger(), "Edge was not a product");

                            // reset the check_for_product_index
                            check_for_product_index = 0;

                            break;
                        }

                    }
                    // check for edge by seeing if the current point is further than the previous point plus a threshold
                    else if (found_first_edge_at) {
                        RCLCPP_INFO(this->get_logger(), "Checking for second edge at point %3d", i);
                        if (check_for_product[0][j] > check_for_product[0][j-1] + PRODUCT_CHECK_THRESHOLD_OUTSIDE) {
                            // detected product
                            found_second_edge_at = j-1;

                            // reset the check_for_product_index
                            check_for_product_index = 0;

                            break;
                        }                        
                    }

                    if (found_first_edge_at && j == PRODUCT_CHECK_BUFFER_SIZE-1) {
                        // increment the index for check_for_product
                        ++check_for_product_index;
                    }
                    if (!found_first_edge_at) {
                        // set the index for check_for_product to 1
                        check_for_product_index = 1;
                        check_for_product[0][0] = check_for_product[0][1];
                        check_for_product[1][0] = check_for_product[1][1];
                    }
                }

                if (found_second_edge_at) {

                    // calculate the x position of front of the product (smallest x value)
                    double front_x = 0.0;
                    for (int k=found_first_edge_at; k<=found_second_edge_at; k++) {
                        if (check_for_product[0][k] < front_x) {
                            front_x = check_for_product[0][k];
                        }
                    }

                    // calculate the y position of the product center
                    double center_y = (check_for_product[1][found_first_edge_at] + check_for_product[1][found_second_edge_at]) / 2;

                    RCLCPP_INFO(this->get_logger(), "Product detected at point: %.4f, %.4f", front_x, center_y);

                    for (int i=0; i<2; i++) {
                        for (int j=0; j<PRODUCT_CHECK_BUFFER_SIZE; j++) {
                            check_for_product[i][j] = 0;
                        }
                    }
                }

            }

            // sensor_msgs::msg::PointCloud2 cloud;
            
            // //projector_.transformLaserScanToPointCloud("laser", *scan_in, cloud, buffer_);
            // projector_.projectLaser(*scan_in, cloud);
            //cloud.header.frame_id = "laser";
            // rclcpp::Time t = rclcpp::Node::now();
            
            
            // cloud.header.stamp = scan_in->header.stamp;
            // publisher_->publish(cloud);
        }

        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
        laser_geometry::LaserProjection projector_;
        // std::shared_ptr<tf2_ros::Buffer> buffer_;
        // std::shared_ptr<tf2_ros::TransformListener> listener_;
        size_t count_;
        rclcpp::Clock::SharedPtr clock_;
    

};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MinimalPublisher>());
    rclcpp::shutdown();
    return 0;
}