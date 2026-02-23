#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <drive_msgs/msg/waypoint.hpp>
#include <drive_msgs/msg/waypoint_array.hpp>
#include <cmath>
#include <mutex>

class PurePursuitController : public rclcpp::Node
{
public:
  PurePursuitController() : Node("pure_pursuit"),
    traj_received_(false), pose_received_(false)
  {
    this->declare_parameter("wheelbase", 1.5);
    this->declare_parameter("min_lookahead", 1.0);
    this->declare_parameter("lookahead_ratio", 0.5);
    this->declare_parameter("max_steer", 0.6);
    this->declare_parameter("pid_kp", 1.0);
    this->declare_parameter("pid_ki", 0.1);
    this->declare_parameter("pid_kd", 0.05);
    this->declare_parameter("max_speed", 3.0);

    wheelbase_ = this->get_parameter("wheelbase").as_double();
    min_lookahead_ = this->get_parameter("min_lookahead").as_double();
    lookahead_ratio_ = this->get_parameter("lookahead_ratio").as_double();
    max_steer_ = this->get_parameter("max_steer").as_double();
    pid_kp_ = this->get_parameter("pid_kp").as_double();
    pid_ki_ = this->get_parameter("pid_ki").as_double();
    pid_kd_ = this->get_parameter("pid_kd").as_double();
    max_speed_ = this->get_parameter("max_speed").as_double();

    sub_traj_ = this->create_subscription<drive_msgs::msg::WaypointArray>(
      "/planning/local_trajectory", 10,
      std::bind(&PurePursuitController::trajectoryCallback, this, std::placeholders::_1));

    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/localization/vehicle_pose", 10,
      std::bind(&PurePursuitController::poseCallback, this, std::placeholders::_1));

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(),
      std::bind(&PurePursuitController::odomCallback, this, std::placeholders::_1));

    pub_cmd_ = this->create_publisher<geometry_msgs::msg::Twist>("/control/cmd_vel_raw", 10);

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&PurePursuitController::controlLoop, this));

    last_control_time_ = this->now();
    RCLCPP_INFO(this->get_logger(), "Pure Pursuit + PID controller initialized");
  }

private:
  void trajectoryCallback(const drive_msgs::msg::WaypointArray::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    trajectory_ = *msg;
    traj_received_ = true;
  }

  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    current_pose_ = *msg;
    pose_received_ = true;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    current_speed_ = msg->twist.twist.linear.x;
  }

  void controlLoop()
  {
    std::lock_guard<std::mutex> lock(mtx_);

    geometry_msgs::msg::Twist cmd;

    if (!traj_received_ || !pose_received_ || trajectory_.waypoints.empty()) {
      cmd.linear.x = 0.0;
      cmd.angular.z = 0.0;
      pub_cmd_->publish(cmd);
      return;
    }

    double px = current_pose_.pose.position.x;
    double py = current_pose_.pose.position.y;
    double yaw = quaternionToYaw(current_pose_.pose.orientation);

    // Self-implemented Pure Pursuit lateral control
    double lookahead_dist = std::max(min_lookahead_,
                                     lookahead_ratio_ * std::abs(current_speed_));

    // Find lookahead point on trajectory
    int lookahead_idx = -1;
    for (size_t i = 0; i < trajectory_.waypoints.size(); ++i) {
      double dx = trajectory_.waypoints[i].pose.pose.position.x - px;
      double dy = trajectory_.waypoints[i].pose.pose.position.y - py;
      double dist = std::sqrt(dx * dx + dy * dy);
      if (dist >= lookahead_dist) {
        lookahead_idx = static_cast<int>(i);
        break;
      }
    }

    if (lookahead_idx < 0) {
      lookahead_idx = static_cast<int>(trajectory_.waypoints.size()) - 1;
    }

    double goal_x = trajectory_.waypoints[lookahead_idx].pose.pose.position.x;
    double goal_y = trajectory_.waypoints[lookahead_idx].pose.pose.position.y;
    double target_speed = trajectory_.waypoints[lookahead_idx].target_speed;

    // Transform lookahead point to vehicle frame
    double dx = goal_x - px;
    double dy = goal_y - py;
    double local_x = dx * std::cos(yaw) + dy * std::sin(yaw);
    double local_y = -dx * std::sin(yaw) + dy * std::cos(yaw);

    double ld_actual = std::sqrt(local_x * local_x + local_y * local_y);
    if (ld_actual < 0.01) ld_actual = 0.01;

    // Pure Pursuit steering: kappa = 2 * sin(alpha) / Ld
    //   where alpha = atan2(local_y, local_x)
    //   steering_angle = atan(kappa * wheelbase)
    double alpha = std::atan2(local_y, local_x);
    double kappa = 2.0 * std::sin(alpha) / ld_actual;
    double steering_angle = std::atan(kappa * wheelbase_);

    // Clamp steering
    steering_angle = std::clamp(steering_angle, -max_steer_, max_steer_);

    // Self-implemented PID longitudinal control
    auto now = this->now();
    double dt = (now - last_control_time_).seconds();
    last_control_time_ = now;
    if (dt <= 0.0 || dt > 1.0) dt = 0.05;

    double speed_error = target_speed - current_speed_;
    integral_error_ += speed_error * dt;
    integral_error_ = std::clamp(integral_error_, -5.0, 5.0);
    double derivative = (speed_error - prev_speed_error_) / dt;
    prev_speed_error_ = speed_error;

    double speed_cmd = pid_kp_ * speed_error +
                       pid_ki_ * integral_error_ +
                       pid_kd_ * derivative;

    // Forward-only: never command backward driving
    speed_cmd = std::clamp(speed_cmd, 0.0, max_speed_);

    // Active braking when target speed is zero
    if (target_speed < 0.01) {
      speed_cmd = 0.0;
      integral_error_ = 0.0;
      prev_speed_error_ = 0.0;
    }

    // Convert to Twist: angular.z = v * tan(delta) / L
    cmd.linear.x = speed_cmd;
    if (speed_cmd > 0.01) {
      cmd.angular.z = speed_cmd * std::tan(steering_angle) / wheelbase_;
    } else {
      cmd.angular.z = 0.0;
    }

    pub_cmd_->publish(cmd);
  }

  static double quaternionToYaw(const geometry_msgs::msg::Quaternion& q)
  {
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  drive_msgs::msg::WaypointArray trajectory_;
  geometry_msgs::msg::PoseStamped current_pose_;
  bool traj_received_, pose_received_;
  double current_speed_ = 0.0;

  double wheelbase_, min_lookahead_, lookahead_ratio_;
  double max_steer_, max_speed_;
  double pid_kp_, pid_ki_, pid_kd_;
  double integral_error_ = 0.0;
  double prev_speed_error_ = 0.0;
  rclcpp::Time last_control_time_;
  std::mutex mtx_;

  rclcpp::Subscription<drive_msgs::msg::WaypointArray>::SharedPtr sub_traj_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PurePursuitController>());
  rclcpp::shutdown();
  return 0;
}
