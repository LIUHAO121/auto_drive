#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Dense>
#include <Eigen/SVD>
#include <tf2/LinearMath/Quaternion.h>
#include <vector>
#include <cmath>
#include <mutex>

class ICPLocalizer : public rclcpp::Node
{
public:
  ICPLocalizer() : Node("icp_localizer"), map_received_(false), pose_received_(false)
  {
    this->declare_parameter("max_iterations", 30);
    this->declare_parameter("convergence_threshold", 0.001);
    this->declare_parameter("max_correspondence_distance", 2.0);

    max_iterations_ = this->get_parameter("max_iterations").as_int();
    convergence_thresh_ = this->get_parameter("convergence_threshold").as_double();
    max_corr_dist_ = this->get_parameter("max_correspondence_distance").as_double();

    sub_cloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/sensing/no_ground_points", rclcpp::SensorDataQoS(),
      std::bind(&ICPLocalizer::cloudCallback, this, std::placeholders::_1));

    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/localization/vehicle_pose", 10,
      std::bind(&ICPLocalizer::poseCallback, this, std::placeholders::_1));

    sub_map_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/map/pointcloud", rclcpp::QoS(1).transient_local(),
      std::bind(&ICPLocalizer::mapCallback, this, std::placeholders::_1));

    pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/localization/icp_pose", 10);

    RCLCPP_INFO(this->get_logger(), "ICP Localizer initialized (PCD map mode)");
  }

private:
  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    current_pose_ = *msg;
    pose_received_ = true;
  }

  void mapCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    map_points_.clear();
    map_points_.reserve(cloud->size());
    for (const auto& p : *cloud) {
      if (std::isfinite(p.x) && std::isfinite(p.y)) {
        map_points_.push_back(Eigen::Vector2d(p.x, p.y));
      }
    }

    map_received_ = !map_points_.empty();
    RCLCPP_INFO(this->get_logger(), "PCD map loaded: %zu reference points",
                map_points_.size());
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!map_received_ || !pose_received_) return;

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    std::vector<Eigen::Vector2d> scan_points;
    scan_points.reserve(cloud->size());
    for (const auto& p : *cloud) {
      scan_points.push_back(Eigen::Vector2d(p.x, p.y));
    }

    if (scan_points.size() < 10) return;

    double tx = current_pose_.pose.position.x;
    double ty = current_pose_.pose.position.y;
    double yaw = quaternionToYaw(current_pose_.pose.orientation);

    std::vector<Eigen::Vector2d> transformed_scan(scan_points.size());
    Eigen::Matrix2d R_init;
    R_init << std::cos(yaw), -std::sin(yaw),
              std::sin(yaw), std::cos(yaw);

    for (size_t i = 0; i < scan_points.size(); ++i) {
      transformed_scan[i] = R_init * scan_points[i] + Eigen::Vector2d(tx, ty);
    }

    // Self-implemented 2D ICP
    Eigen::Matrix2d total_R = Eigen::Matrix2d::Identity();
    Eigen::Vector2d total_t = Eigen::Vector2d::Zero();

    for (int iter = 0; iter < max_iterations_; ++iter) {
      std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> correspondences;
      for (const auto& sp : transformed_scan) {
        double min_dist = std::numeric_limits<double>::max();
        Eigen::Vector2d closest;
        for (const auto& mp : map_points_) {
          double d = (sp - mp).squaredNorm();
          if (d < min_dist) {
            min_dist = d;
            closest = mp;
          }
        }
        if (std::sqrt(min_dist) < max_corr_dist_) {
          correspondences.push_back({sp, closest});
        }
      }

      if (correspondences.size() < 5) break;

      Eigen::Vector2d mean_scan = Eigen::Vector2d::Zero();
      Eigen::Vector2d mean_map = Eigen::Vector2d::Zero();
      for (const auto& [s, m] : correspondences) {
        mean_scan += s;
        mean_map += m;
      }
      mean_scan /= correspondences.size();
      mean_map /= correspondences.size();

      Eigen::Matrix2d W = Eigen::Matrix2d::Zero();
      for (const auto& [s, m] : correspondences) {
        W += (s - mean_scan) * (m - mean_map).transpose();
      }

      Eigen::JacobiSVD<Eigen::Matrix2d> svd(W, Eigen::ComputeFullU | Eigen::ComputeFullV);
      Eigen::Matrix2d R_step = svd.matrixV() * svd.matrixU().transpose();

      if (R_step.determinant() < 0) {
        Eigen::Matrix2d V = svd.matrixV();
        V.col(1) *= -1;
        R_step = V * svd.matrixU().transpose();
      }

      Eigen::Vector2d t_step = mean_map - R_step * mean_scan;

      for (auto& sp : transformed_scan) {
        sp = R_step * sp + t_step;
      }

      total_R = R_step * total_R;
      total_t = R_step * total_t + t_step;

      double translation_change = t_step.norm();
      double rotation_change = std::abs(std::atan2(R_step(1, 0), R_step(0, 0)));
      if (translation_change < convergence_thresh_ && rotation_change < convergence_thresh_) {
        break;
      }
    }

    double final_yaw = yaw + std::atan2(total_R(1, 0), total_R(0, 0));
    Eigen::Vector2d final_pos = total_R * Eigen::Vector2d(tx, ty) + total_t;

    geometry_msgs::msg::PoseStamped icp_pose;
    icp_pose.header.stamp = msg->header.stamp;
    icp_pose.header.frame_id = "map";
    icp_pose.pose.position.x = final_pos.x();
    icp_pose.pose.position.y = final_pos.y();
    icp_pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, final_yaw);
    icp_pose.pose.orientation.x = q.x();
    icp_pose.pose.orientation.y = q.y();
    icp_pose.pose.orientation.z = q.z();
    icp_pose.pose.orientation.w = q.w();

    pub_pose_->publish(icp_pose);
  }

  static double quaternionToYaw(const geometry_msgs::msg::Quaternion& q)
  {
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  bool map_received_;
  bool pose_received_;
  int max_iterations_;
  double convergence_thresh_;
  double max_corr_dist_;

  geometry_msgs::msg::PoseStamped current_pose_;
  std::vector<Eigen::Vector2d> map_points_;
  std::mutex mtx_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_map_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ICPLocalizer>());
  rclcpp::shutdown();
  return 0;
}
