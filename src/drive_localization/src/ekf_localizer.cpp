#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <Eigen/Dense>
#include <cmath>
#include <mutex>

class EKFLocalizer : public rclcpp::Node
{
public:
  EKFLocalizer() : Node("ekf_localizer"), initialized_(false)
  {
    this->declare_parameter("use_icp_correction", false);
    use_icp_ = this->get_parameter("use_icp_correction").as_bool();

    // State: [x, y, yaw, v, yaw_rate]
    x_ = Eigen::VectorXd::Zero(5);
    P_ = Eigen::MatrixXd::Identity(5, 5);
    P_(0, 0) = 1.0;
    P_(1, 1) = 1.0;
    P_(2, 2) = 0.1;
    P_(3, 3) = 1.0;
    P_(4, 4) = 0.1;

    Q_ = Eigen::MatrixXd::Zero(5, 5);
    Q_(0, 0) = 0.01;
    Q_(1, 1) = 0.01;
    Q_(2, 2) = 0.005;
    Q_(3, 3) = 0.1;
    Q_(4, 4) = 0.05;

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", rclcpp::SensorDataQoS(),
      std::bind(&EKFLocalizer::imuCallback, this, std::placeholders::_1));

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(),
      std::bind(&EKFLocalizer::odomCallback, this, std::placeholders::_1));

    sub_icp_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/localization/icp_pose", 10,
      std::bind(&EKFLocalizer::icpCallback, this, std::placeholders::_1));

    pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/localization/vehicle_pose", 10);

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&EKFLocalizer::timerCallback, this));

    last_predict_time_ = this->now();
    RCLCPP_INFO(this->get_logger(), "EKF Localizer initialized (odom + IMU + ICP, no GPS)");
  }

private:
  void predict(double dt)
  {
    if (dt <= 0.0 || dt > 0.5) return;

    double yaw = x_(2), v = x_(3), w = x_(4);

    x_(0) += v * std::cos(yaw) * dt;
    x_(1) += v * std::sin(yaw) * dt;
    x_(2) = normalizeAngle(x_(2) + w * dt);

    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(5, 5);
    F(0, 2) = -v * std::sin(yaw) * dt;
    F(0, 3) = std::cos(yaw) * dt;
    F(1, 2) = v * std::cos(yaw) * dt;
    F(1, 3) = std::sin(yaw) * dt;
    F(2, 4) = dt;

    P_ = F * P_ * F.transpose() + Q_ * dt;
    enforceSymmetry();
  }

  bool update(const Eigen::VectorXd& z, const Eigen::MatrixXd& H,
              const Eigen::MatrixXd& R, bool has_angle_at = false, int angle_idx = -1)
  {
    if (x_.hasNaN() || P_.hasNaN() || z.hasNaN()) return false;

    Eigen::VectorXd y = z - H * x_;
    if (y.hasNaN()) return false;

    if (has_angle_at && angle_idx >= 0 && angle_idx < y.size()) {
      y(angle_idx) = normalizeAngle(y(angle_idx));
    }

    for (int i = 0; i < y.size(); ++i) {
      if (!std::isfinite(y(i)) || std::abs(y(i)) > 100.0) return false;
    }

    Eigen::MatrixXd S = H * P_ * H.transpose() + R;
    double det = S.determinant();
    if (!std::isfinite(det) || std::abs(det) < 1e-15) return false;

    Eigen::MatrixXd S_inv = S.inverse();
    if (S_inv.hasNaN()) return false;

    Eigen::MatrixXd K = P_ * H.transpose() * S_inv;
    if (K.hasNaN()) return false;

    Eigen::VectorXd dx = K * y;
    if (dx.hasNaN()) return false;

    x_ += dx;
    x_(2) = normalizeAngle(x_(2));
    x_(3) = std::clamp(x_(3), -10.0, 10.0);
    x_(4) = std::clamp(x_(4), -3.0, 3.0);

    Eigen::MatrixXd I5 = Eigen::MatrixXd::Identity(5, 5);
    P_ = (I5 - K * H) * P_;
    enforceSymmetry();
    enforceMinVariance();

    return !x_.hasNaN();
  }

  void enforceSymmetry()
  {
    P_ = (P_ + P_.transpose()) / 2.0;
  }

  void enforceMinVariance()
  {
    const double min_var[] = {0.001, 0.001, 0.0001, 0.001, 0.0001};
    for (int i = 0; i < 5; ++i) {
      if (P_(i, i) < min_var[i]) P_(i, i) = min_var[i];
    }
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!initialized_) return;

    double wz = msg->angular_velocity.z;
    if (!std::isfinite(wz)) return;

    Eigen::VectorXd z(1);
    z(0) = wz;

    Eigen::MatrixXd H(1, 5);
    H << 0, 0, 0, 0, 1;

    Eigen::MatrixXd R(1, 1);
    R << 0.05;

    update(z, H, R);
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);

    double ox = msg->pose.pose.position.x;
    double oy = msg->pose.pose.position.y;
    double odom_yaw = quaternionToYaw(msg->pose.pose.orientation);
    double vx = msg->twist.twist.linear.x;
    double wz = msg->twist.twist.angular.z;

    if (!std::isfinite(ox) || !std::isfinite(oy) || !std::isfinite(odom_yaw)) return;

    if (!initialized_) {
      x_(0) = ox;
      x_(1) = oy;
      x_(2) = odom_yaw;
      x_(3) = std::isfinite(vx) ? vx : 0.0;
      x_(4) = std::isfinite(wz) ? wz : 0.0;
      initialized_ = true;
      RCLCPP_INFO(this->get_logger(), "EKF initialized from odom at (%.2f, %.2f, yaw=%.2f)",
                  ox, oy, odom_yaw);
      return;
    }

    // Update position (x, y) from odom
    Eigen::VectorXd z_pos(2);
    z_pos << ox, oy;

    Eigen::MatrixXd H_pos(2, 5);
    H_pos << 1, 0, 0, 0, 0,
             0, 1, 0, 0, 0;

    Eigen::MatrixXd R_pos(2, 2);
    R_pos << 0.01, 0,
             0, 0.01;

    update(z_pos, H_pos, R_pos);

    // Update yaw from odom
    if (std::isfinite(odom_yaw)) {
      Eigen::VectorXd z_yaw(1);
      z_yaw(0) = odom_yaw;

      Eigen::MatrixXd H_yaw(1, 5);
      H_yaw << 0, 0, 1, 0, 0;

      Eigen::MatrixXd R_yaw(1, 1);
      R_yaw << 0.01;

      update(z_yaw, H_yaw, R_yaw, true, 0);
    }

    // Update velocity
    if (std::isfinite(vx)) {
      Eigen::VectorXd z_v(1);
      z_v(0) = vx;

      Eigen::MatrixXd H_v(1, 5);
      H_v << 0, 0, 0, 1, 0;

      Eigen::MatrixXd R_v(1, 1);
      R_v << 0.1;

      update(z_v, H_v, R_v);
    }

    // Update yaw rate
    if (std::isfinite(wz)) {
      Eigen::VectorXd z_w(1);
      z_w(0) = wz;

      Eigen::MatrixXd H_w(1, 5);
      H_w << 0, 0, 0, 0, 1;

      Eigen::MatrixXd R_w(1, 1);
      R_w << 0.1;

      update(z_w, H_w, R_w);
    }
  }

  void icpCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!use_icp_) return;
    std::lock_guard<std::mutex> lock(mtx_);
    if (!initialized_) return;

    double icp_yaw = quaternionToYaw(msg->pose.orientation);

    Eigen::VectorXd z(3);
    z << msg->pose.position.x, msg->pose.position.y, icp_yaw;

    Eigen::MatrixXd H(3, 5);
    H << 1, 0, 0, 0, 0,
         0, 1, 0, 0, 0,
         0, 0, 1, 0, 0;

    Eigen::MatrixXd R(3, 3);
    R << 0.1, 0, 0,
         0, 0.1, 0,
         0, 0, 0.05;

    update(z, H, R, true, 2);
  }

  void timerCallback()
  {
    std::lock_guard<std::mutex> lock(mtx_);

    auto now = this->now();
    if (now.nanoseconds() == 0) return;
    double dt = (now - last_predict_time_).seconds();
    if (dt <= 0.0) return;
    last_predict_time_ = now;

    if (!initialized_) return;

    predict(dt);

    if (x_.hasNaN()) {
      resetState();
      return;
    }

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = now;
    pose_msg.header.frame_id = "map";
    pose_msg.pose.position.x = x_(0);
    pose_msg.pose.position.y = x_(1);
    pose_msg.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, x_(2));
    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();

    pub_pose_->publish(pose_msg);

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = now;
    tf_msg.header.frame_id = "map";
    tf_msg.child_frame_id = "odom";
    tf_msg.transform.translation.x = 0.0;
    tf_msg.transform.translation.y = 0.0;
    tf_msg.transform.translation.z = 0.0;
    tf_msg.transform.rotation.w = 1.0;
    tf_broadcaster_->sendTransform(tf_msg);
  }

  void resetState()
  {
    x_ = Eigen::VectorXd::Zero(5);
    P_ = Eigen::MatrixXd::Identity(5, 5);
    initialized_ = false;
    RCLCPP_WARN(this->get_logger(), "EKF state reset due to NaN");
  }

  static double normalizeAngle(double angle)
  {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
  }

  static double quaternionToYaw(const geometry_msgs::msg::Quaternion& q)
  {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  Eigen::VectorXd x_;
  Eigen::MatrixXd P_;
  Eigen::MatrixXd Q_;
  bool initialized_;
  bool use_icp_;

  rclcpp::Time last_predict_time_;
  std::mutex mtx_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_icp_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EKFLocalizer>());
  rclcpp::shutdown();
  return 0;
}
