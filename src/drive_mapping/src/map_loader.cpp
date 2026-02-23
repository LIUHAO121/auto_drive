#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <string>
#include <vector>
#include <cmath>
#include <limits>

class MapLoader : public rclcpp::Node
{
public:
  MapLoader() : Node("map_loader")
  {
    this->declare_parameter("map_pcd", "");
    this->declare_parameter("grid_resolution", 0.5);
    this->declare_parameter("obstacle_min_height", 0.65);
    this->declare_parameter("obstacle_max_height", 2.0);
    this->declare_parameter("obstacle_min_points", 2);

    pub_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/map/pointcloud", rclcpp::QoS(1).transient_local());

    pub_grid_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local());

    std::string pcd_path = this->get_parameter("map_pcd").as_string();
    if (pcd_path.empty()) {
      RCLCPP_ERROR(this->get_logger(), "No map_pcd parameter provided");
      return;
    }

    if (loadPCD(pcd_path)) {
      double grid_res = this->get_parameter("grid_resolution").as_double();
      generateOccupancyGrid(grid_res);
      publishAll();
      timer_ = this->create_wall_timer(
        std::chrono::seconds(30),
        std::bind(&MapLoader::publishAll, this));
      RCLCPP_INFO(this->get_logger(), "PCD map loaded and publishing");
    }
  }

private:
  bool loadPCD(const std::string& pcd_path)
  {
    cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_path, *cloud_) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Cannot load PCD: %s", pcd_path.c_str());
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "Loaded PCD: %zu points from %s",
                cloud_->size(), pcd_path.c_str());
    return true;
  }

  void generateOccupancyGrid(double resolution)
  {
    if (!cloud_ || cloud_->empty()) return;

    double min_h = this->get_parameter("obstacle_min_height").as_double();
    double max_h = this->get_parameter("obstacle_max_height").as_double();
    int min_pts = this->get_parameter("obstacle_min_points").as_int();

    float min_x = std::numeric_limits<float>::max();
    float max_x = std::numeric_limits<float>::lowest();
    float min_y = std::numeric_limits<float>::max();
    float max_y = std::numeric_limits<float>::lowest();

    for (const auto& p : *cloud_) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;
      if (p.x < min_x) min_x = p.x;
      if (p.x > max_x) max_x = p.x;
      if (p.y < min_y) min_y = p.y;
      if (p.y > max_y) max_y = p.y;
    }

    float margin = 5.0f;
    min_x -= margin; min_y -= margin;
    max_x += margin; max_y += margin;

    int width = static_cast<int>(std::ceil((max_x - min_x) / resolution));
    int height = static_cast<int>(std::ceil((max_y - min_y) / resolution));

    grid_.header.frame_id = "map";
    grid_.info.resolution = resolution;
    grid_.info.width = width;
    grid_.info.height = height;
    grid_.info.origin.position.x = min_x;
    grid_.info.origin.position.y = min_y;
    grid_.info.origin.orientation.w = 1.0;
    grid_.data.assign(width * height, 0);

    // Count points per cell, only considering points in obstacle height range
    std::vector<int> cell_counts(width * height, 0);
    int total_obstacle_pts = 0;
    for (const auto& p : *cloud_) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      if (p.z < min_h || p.z > max_h) continue;
      total_obstacle_pts++;
      int gx = static_cast<int>((p.x - min_x) / resolution);
      int gy = static_cast<int>((p.y - min_y) / resolution);
      if (gx >= 0 && gx < width && gy >= 0 && gy < height) {
        cell_counts[gy * width + gx]++;
      }
    }

    int occupied_cells = 0;
    for (int i = 0; i < width * height; ++i) {
      if (cell_counts[i] >= min_pts) {
        grid_.data[i] = 100;
        occupied_cells++;
      }
    }

    double pct = 100.0 * occupied_cells / (width * height);
    RCLCPP_INFO(this->get_logger(),
      "OccupancyGrid %dx%d (res=%.2f): %d/%d cells occupied (%.1f%%), "
      "height filter [%.2f, %.2f], min_points=%d, filtered pts=%d/%zu",
      width, height, resolution, occupied_cells, width * height, pct,
      min_h, max_h, min_pts, total_obstacle_pts, cloud_->size());
  }

  void publishAll()
  {
    if (cloud_ && !cloud_->empty()) {
      sensor_msgs::msg::PointCloud2 cloud_msg;
      pcl::toROSMsg(*cloud_, cloud_msg);
      cloud_msg.header.stamp = this->now();
      cloud_msg.header.frame_id = "map";
      pub_cloud_->publish(cloud_msg);
    }

    if (!grid_.data.empty()) {
      grid_.header.stamp = this->now();
      pub_grid_->publish(grid_);
    }
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_;
  nav_msgs::msg::OccupancyGrid grid_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_grid_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapLoader>());
  rclcpp::shutdown();
  return 0;
}
