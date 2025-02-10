#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#define MAX_PRODUCT_DETECTION_DISTANCE_X 0.5
#define MAX_PRODUCT_DETECTION_DISTANCE_Y 0.2
#define PRODUCT_CHECK_THRESHOLD_OUTSIDE 0.1
#define PRODUCT_CHECK_THRESHOLD_INSIDE 0.02
#define MIN_PRODUCT_DETECTION_POINTS 2
#define MAX_PRODUCT_DETECTION_POINTS 8
#define ANGLE_THRESHOLD 55 * M_PI / 180
// TODO: replace with transform from base_link to scan_link
#define X_OFFSET -0.024
#define Y_OFFSET -0.01

#define PRODUCT_DIAMETER 0.025


class Scan2Position : public rclcpp::Node 
{
    public:
        Scan2Position(): Node("scan_2_position")
        {
            // subscribe to the scan topic
            subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "/scan", 
                rclcpp::QoS(rclcpp::SystemDefaultsQoS()), 
                std::bind(&Scan2Position::scanCallback, 
                this, std::placeholders::_1));
            RCLCPP_INFO(this->get_logger(), "Scan2Position Started!");
        }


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


            for (size_t i=0; i<x_coordinates.size()-MAX_PRODUCT_DETECTION_POINTS; i++) {
                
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
                for (size_t j=1; j<MAX_PRODUCT_DETECTION_POINTS; j++) {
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


                RCLCPP_INFO(this->get_logger(), "Product detected at point: %.4f, %.4f; between y (%.4f, %.4f)", position_x, position_y, y_coordinates[i+1], y_coordinates[i+found_second_edge_at]);

                // skip the points that are part of the product
                i += found_second_edge_at;

            }
        }

        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
    
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Scan2Position>());
    rclcpp::shutdown();
    return 0;
}