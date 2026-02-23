#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <Eigen/Dense>
#include <random>
#include <vector>
#include <cmath>

class PointCloudPreprocessor : public rclcpp::Node
{
public:
  PointCloudPreprocessor() : Node("pointcloud_preprocessor")
  {
    this->declare_parameter("voxel_size", 0.2);
    this->declare_parameter("ransac_iterations", 100);
    this->declare_parameter("ransac_distance_threshold", 0.15);
    this->declare_parameter("roi_x_min", -5.0);
    this->declare_parameter("roi_x_max", 50.0);
    this->declare_parameter("roi_y_min", -25.0);
    this->declare_parameter("roi_y_max", 25.0);
    this->declare_parameter("roi_z_min", -1.5);
    this->declare_parameter("roi_z_max", 3.0);
    this->declare_parameter("self_x_min", -1.5);
    this->declare_parameter("self_x_max", 1.5);
    this->declare_parameter("self_y_min", -0.8);
    this->declare_parameter("self_y_max", 0.8);

    voxel_size_ = this->get_parameter("voxel_size").as_double();
    ransac_iter_ = this->get_parameter("ransac_iterations").as_int();
    ransac_thresh_ = this->get_parameter("ransac_distance_threshold").as_double();
    roi_x_min_ = this->get_parameter("roi_x_min").as_double();
    roi_x_max_ = this->get_parameter("roi_x_max").as_double();
    roi_y_min_ = this->get_parameter("roi_y_min").as_double();
    roi_y_max_ = this->get_parameter("roi_y_max").as_double();
    roi_z_min_ = this->get_parameter("roi_z_min").as_double();
    roi_z_max_ = this->get_parameter("roi_z_max").as_double();
    self_x_min_ = this->get_parameter("self_x_min").as_double();
    self_x_max_ = this->get_parameter("self_x_max").as_double();
    self_y_min_ = this->get_parameter("self_y_min").as_double();
    self_y_max_ = this->get_parameter("self_y_max").as_double();

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/velodyne_points", rclcpp::SensorDataQoS(),
      std::bind(&PointCloudPreprocessor::callback, this, std::placeholders::_1));

    pub_ground_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/sensing/ground_points", 10);
    pub_no_ground_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/sensing/no_ground_points", 10);

    RCLCPP_INFO(this->get_logger(), "PointCloud preprocessor initialized");
  }

private:
  void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    if (cloud->empty()) return;

    // 1. ROI crop
    auto cropped = roiCrop(cloud);
    if (cropped->size() < 10) return;

    // 2. Voxel grid downsampling (PCL library - data processing)
    auto downsampled = voxelFilter(cropped);
    if (downsampled->size() < 10) return;

    // 3. RANSAC ground removal (self-implemented)
    pcl::PointCloud<pcl::PointXYZ>::Ptr ground(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr no_ground(new pcl::PointCloud<pcl::PointXYZ>);
    ransacGroundRemoval(downsampled, ground, no_ground);

    // Publish
    sensor_msgs::msg::PointCloud2 ground_msg, no_ground_msg;
    pcl::toROSMsg(*ground, ground_msg);
    pcl::toROSMsg(*no_ground, no_ground_msg);

    ground_msg.header = msg->header;
    no_ground_msg.header = msg->header;

    pub_ground_->publish(ground_msg);
    pub_no_ground_->publish(no_ground_msg);
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr roiCrop(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& input)
  {
    auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    output->reserve(input->size());
    for (const auto& p : *input) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
        continue;
      if (p.x >= roi_x_min_ && p.x <= roi_x_max_ &&
          p.y >= roi_y_min_ && p.y <= roi_y_max_ &&
          p.z >= roi_z_min_ && p.z <= roi_z_max_) {
        // Exclude points on the vehicle body
        if (p.x >= self_x_min_ && p.x <= self_x_max_ &&
            p.y >= self_y_min_ && p.y <= self_y_max_) {
          continue;
        }
        output->push_back(p);
      }
    }
    return output;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr voxelFilter(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& input)
  {
    auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(input);
    vg.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    vg.filter(*output);
    return output;
  }

  // Self-implemented RANSAC ground plane removal
  void ransacGroundRemoval(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& input,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& ground,
    pcl::PointCloud<pcl::PointXYZ>::Ptr& no_ground)
  {
    const size_t n = input->size();
    if (n < 3) {
      *no_ground = *input;
      return;
    }

    std::mt19937 rng(42);
    std::uniform_int_distribution<size_t> dist(0, n - 1);

    Eigen::Vector4d best_plane(0, 0, 1, 0);
    int best_inlier_count = 0;

    for (int iter = 0; iter < ransac_iter_; ++iter) {
      size_t i1 = dist(rng), i2 = dist(rng), i3 = dist(rng);
      if (i1 == i2 || i2 == i3 || i1 == i3) continue;

      Eigen::Vector3d p1((*input)[i1].x, (*input)[i1].y, (*input)[i1].z);
      Eigen::Vector3d p2((*input)[i2].x, (*input)[i2].y, (*input)[i2].z);
      Eigen::Vector3d p3((*input)[i3].x, (*input)[i3].y, (*input)[i3].z);

      Eigen::Vector3d v1 = p2 - p1;
      Eigen::Vector3d v2 = p3 - p1;
      Eigen::Vector3d normal = v1.cross(v2);

      if (normal.norm() < 1e-6) continue;
      normal.normalize();

      // Ground plane should be roughly horizontal (normal ~= [0,0,1])
      if (std::abs(normal.z()) < 0.7) continue;

      double d = -normal.dot(p1);

      int inlier_count = 0;
      for (size_t i = 0; i < n; ++i) {
        double distance = std::abs(
          normal.x() * (*input)[i].x +
          normal.y() * (*input)[i].y +
          normal.z() * (*input)[i].z + d);
        if (distance < ransac_thresh_) {
          ++inlier_count;
        }
      }

      if (inlier_count > best_inlier_count) {
        best_inlier_count = inlier_count;
        best_plane = Eigen::Vector4d(normal.x(), normal.y(), normal.z(), d);
      }
    }

    ground->reserve(best_inlier_count);
    no_ground->reserve(n - best_inlier_count);

    for (size_t i = 0; i < n; ++i) {
      double distance = std::abs(
        best_plane(0) * (*input)[i].x +
        best_plane(1) * (*input)[i].y +
        best_plane(2) * (*input)[i].z + best_plane(3));

      if (distance < ransac_thresh_) {
        ground->push_back((*input)[i]);
      } else {
        no_ground->push_back((*input)[i]);
      }
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_no_ground_;

  double voxel_size_;
  int ransac_iter_;
  double ransac_thresh_;
  double roi_x_min_, roi_x_max_;
  double roi_y_min_, roi_y_max_;
  double roi_z_min_, roi_z_max_;
  double self_x_min_, self_x_max_;
  double self_y_min_, self_y_max_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudPreprocessor>());
  rclcpp::shutdown();
  return 0;
}
