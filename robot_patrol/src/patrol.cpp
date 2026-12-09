// include headfiles
#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <functional>
#include <string>

// Create a class named Patrol inherits from Node class.
class Patrol : public rclcpp::Node {
public:
  Patrol(const std::string &patrol_name, double timer_period = 0.1)
      : Node(patrol_name), direction_(0.0), linear_vel_x_(0.0),
        angular_vel_z_(0.0) {
    // Show timer period
    RCLCPP_INFO(this->get_logger(), "timer period:%4.2f", timer_period);

    // make a subscriber for listen to the laser topic
    auto qos = rclcpp::QoS(10).reliability(
        rclcpp::ReliabilityPolicy::Reliable); // is the most used to read
                                              // LaserScan data
    subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/fastbot_1/scan", qos,
        std::bind(&Patrol::laserscan_callback, this, std::placeholders::_1));

    // make a publisher for publishing to topic /cmd_vel

    // make a timer with 10Hz frequence bind to
    //// a callback function called move_callback
    //// that call move_robot for publishing move command.
    //// This timer put into thread 1

    // make another timer with 100Hz
    //// for determing direction.
    //// This timer put into thread 2
  }

private:
  double direction_;     // in radians, toward the most open area.
  double linear_vel_x_;  // desired robot linear velocity in X
  double angular_vel_z_; // desired robot angular velocity in Z

private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscriber_;

private:
  // callback functions
  //  For call publich_move_command()
  void move_callback() { publich_move_command(); }
  // subscription callback
  void laserscan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    update_angular_direction(msg);
  }

  // robot control related functions
  //  update angular direction in Z
  void
  update_angular_direction(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    // get laser data
    RCLCPP_INFO(this->get_logger(), "get laser data.");
    // get angle_min
    float angle_min = msg->angle_min;
    RCLCPP_INFO(this->get_logger(), "Min Angle:%f", angle_min);
    // get angle_max
    float angle_max = msg->angle_max;
    RCLCPP_INFO(this->get_logger(), "Max Angle:%f", angle_max);
    // get angle_increment
    float angle_increment = msg->angle_increment;
    RCLCPP_INFO(this->get_logger(), "Angle Increment:%f", angle_increment);

    //--- for debug #1 ---
    // Find the minimum distance in the ranges array
    float min_distance =
        *std::min_element(msg->ranges.begin(), msg->ranges.end());
    // Log the minimum distance value
    RCLCPP_INFO(this->get_logger(), "Minimum distance: %.2f meters",
                min_distance);
    //--- end for debug #1 ---
    // checking front obstacle whether exist or not (distance < 35cm )
    RCLCPP_INFO(this->get_logger(), "checking robot front.");

    // while front obstacle exist, find most open direction.
    RCLCPP_INFO(this->get_logger(),
                "obstacle in front, find the most open direction.");
    calculate_direction();
    // while front obstacle does not exist, reset direction to zero.
    RCLCPP_INFO(this->get_logger(), "front open, direction reset to zero.");
  }
  // calculate direction
  void calculate_direction() {
    RCLCPP_INFO(this->get_logger(), "Start calculating direction");

    RCLCPP_INFO(this->get_logger(), "End calculating direction");
  }

  // publish move command
  void publich_move_command() {
    double linear_vel_x = 0.1;        // in m/s
    double angular_vel_z = 0.0;       // in radians
    angular_vel_z = direction_ / 2.0; // dependance on open area direction
    // Show desired velocity on terminal
    RCLCPP_INFO(this->get_logger(), "velocity: linear X:%5.2f; angular Z:%5.2f",
                linear_vel_x, angular_vel_z);
    // publishing to /cmd_vel
  }
};

// Main function
int main(int argc, char **argv) {
  // initialize the ROS2 communication
  rclcpp::init(argc, argv);
  // declare the node constructor
  auto node = std::make_shared<Patrol>("patrol", 0.1);
  // keeps the node alive, waits for a request to kill the node (ctrl+c)
  rclcpp::spin(node);
  // shutdown the ROS2 communication
  rclcpp::shutdown();
  return 0;
}