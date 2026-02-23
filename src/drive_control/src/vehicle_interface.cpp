#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

// Vehicle interface - safety gateway between control algorithms and Gazebo.
// Subscribes /control/cmd_vel_raw, applies safety limits, publishes /cmd_vel.

class VehicleInterface : public rclcpp::Node
{
public:
  VehicleInterface() : Node("vehicle_interface")
  {
    this->declare_parameter("max_linear_speed", 5.0);
    this->declare_parameter("max_angular_speed", 2.0);
    this->declare_parameter("emergency_stop", false);

    max_linear_ = this->get_parameter("max_linear_speed").as_double();
    max_angular_ = this->get_parameter("max_angular_speed").as_double();

    sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/control/cmd_vel_raw", 10,
      std::bind(&VehicleInterface::cmdCallback, this, std::placeholders::_1));

    pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // Safety watchdog: publish zero if no commands received recently
    watchdog_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&VehicleInterface::watchdogCallback, this));

    last_cmd_time_ = this->now();
    RCLCPP_INFO(this->get_logger(), "Vehicle interface initialized");
  }

private:
  void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_cmd_time_ = this->now();

    bool e_stop = this->get_parameter("emergency_stop").as_bool();
    if (e_stop) {
      geometry_msgs::msg::Twist stop;
      pub_->publish(stop);
      return;
    }

    geometry_msgs::msg::Twist cmd = *msg;
    cmd.linear.x = std::clamp(cmd.linear.x, -max_linear_, max_linear_);
    cmd.angular.z = std::clamp(cmd.angular.z, -max_angular_, max_angular_);

    pub_->publish(cmd);
  }

  void watchdogCallback()
  {
    auto elapsed = (this->now() - last_cmd_time_).seconds();
    if (elapsed > 1.0) {
      geometry_msgs::msg::Twist stop;
      pub_->publish(stop);
    }
  }

  double max_linear_, max_angular_;
  rclcpp::Time last_cmd_time_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VehicleInterface>());
  rclcpp::shutdown();
  return 0;
}
