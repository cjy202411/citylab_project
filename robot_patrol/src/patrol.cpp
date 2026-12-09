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

    // checking front obstacle, front: -15 degree (-0.26179938) to 15 degree
    // (0.26179938)
    //// Do the filter
    bool obstacle_flag{false};
    const float obstacle_closer_distance = 0.35; // meter
    //    float min_in_range = 20;                     // meter
    const float PI = 3.1415926f;
    const float FACTOR_DEG2RAD = PI / 180.0f;
    const float FACTOR_RAD2DEG = 180.0f / PI;
    //    const float area_range_rad = 30.0f * FACTOR_DEG2RAD;
    const float front_start_angle_rad = -15.0f * FACTOR_DEG2RAD;
    const float front_end_angle_rad = 15.0f * FACTOR_DEG2RAD;

    // find concern laser rays start index and angle
    int concern_laser_rays_start_index =
        ceil((-PI / 2 - angle_min) / angle_increment);
    float concern_laser_rays_start_angle_rad =
        angle_increment * concern_laser_rays_start_index;
    RCLCPP_INFO(this->get_logger(),
                "Concern_laser_rays start at index:%d, ang:%f",
                concern_laser_rays_start_index,
                concern_laser_rays_start_angle_rad * FACTOR_RAD2DEG);
    // find concern laser rays end index and angle
    int concern_laser_rays_end_index =
        floor((PI / 2 - angle_min) / angle_increment);
    float concern_laser_rays_end_angle_rad =
        angle_increment * concern_laser_rays_end_index;
    RCLCPP_INFO(this->get_logger(),
                "Concern_laser_rays end at index:%d, ang:%f",
                concern_laser_rays_end_index,
                concern_laser_rays_end_angle_rad * FACTOR_RAD2DEG);
    // get all concern rays
    obstacle_flag = false;
    float the_most_open_direction = direction_;
    float the_most_open_range = 0.0f;
    for (size_t i = size_t(concern_laser_rays_start_index);
         i < size_t(concern_laser_rays_end_index); ++i) {
      float r = msg->ranges[i];

      // 1. Ignor NaN、+inf、-inf
      // 2. Make sure range valid
      if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max) {
        float present_angle = msg->angle_min + i * msg->angle_increment;
        // 在此處理有效的距離 r 與對應角度 angle
        // check front obstacle exist or not
        if (present_angle >= front_start_angle_rad &&
            present_angle <= front_end_angle_rad) {
          if (!obstacle_flag && r <= obstacle_closer_distance) {
            obstacle_flag = true; // Obstacle exist
            RCLCPP_INFO(this->get_logger(),
                        "Obstacle at front: %f m, %f degree", r,
                        present_angle * FACTOR_RAD2DEG);
            RCLCPP_INFO(this->get_logger(), "Turn to the most open direction");
          } // else if (!obstacle_flag) {
          //  obstacle_flag = false;
          //}
        } else {
          // find the most open direction
          if (r > the_most_open_range) {
            the_most_open_range = r;                 // update the range
            the_most_open_direction = present_angle; // update the angle
          }
        }
      }
    }
    if (obstacle_flag) {
      direction_ = the_most_open_direction;
      RCLCPP_INFO(this->get_logger(),
                  "The most open direction:%f deg, range:%f m",
                  direction_ * FACTOR_RAD2DEG, the_most_open_range);
      RCLCPP_INFO(this->get_logger(), "Robot Turning toward the direction");
      // call move to turn;
    } else {
      direction_ = 0.0; // go forward
      RCLCPP_INFO(this->get_logger(), "Robot go forward");
      // call move go forward;
    }

    /*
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
    */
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