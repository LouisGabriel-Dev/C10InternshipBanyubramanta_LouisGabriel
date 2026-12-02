#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "geometry_msgs/msg/twist.hpp"

class JoyController : public rclcpp::Node
{
public:
  JoyController() : Node("joy_controller")
  {
    pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    sub_ = create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 10,
      [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x  = msg->axes[1];  // stick kiri ↕  -> x (maju/mundur)
        cmd.linear.y  = msg->axes[0];  // stick kiri ↔  -> y (geser)
        cmd.linear.z  = msg->axes[4];  // stick kanan ↕ -> depth
        cmd.angular.z = msg->axes[3];  // stick kanan ↔ -> yaw
        pub_->publish(cmd);
      });
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JoyController>());
  rclcpp::shutdown();
  return 0;
}