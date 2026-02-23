#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <drive_msgs/msg/detected_object.hpp>
#include <drive_msgs/msg/detected_object_array.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <queue>
#include <vector>
#include <cmath>
#include <limits>
#include <mutex>

class ObstacleDetector : public rclcpp::Node
{
public:
  ObstacleDetector() : Node("obstacle_detector"), pose_received_(false)
  {
    this->declare_parameter("cluster_tolerance", 0.3);
    this->declare_parameter("min_cluster_size", 3);
    this->declare_parameter("max_cluster_size", 500);

    cluster_tolerance_ = this->get_parameter("cluster_tolerance").as_double();
    min_cluster_size_ = this->get_parameter("min_cluster_size").as_int();
    max_cluster_size_ = this->get_parameter("max_cluster_size").as_int();

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/sensing/no_ground_points", rclcpp::SensorDataQoS(),
      std::bind(&ObstacleDetector::callback, this, std::placeholders::_1));

    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/localization/vehicle_pose", 10,
      std::bind(&ObstacleDetector::poseCallback, this, std::placeholders::_1));

    pub_objects_ = this->create_publisher<drive_msgs::msg::DetectedObjectArray>(
      "/perception/detected_objects", 10);
    pub_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/perception/markers", 10);

    RCLCPP_INFO(this->get_logger(), "Obstacle detector initialized");
  }

private:
  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(pose_mtx_);
    current_pose_ = *msg;
    pose_received_ = true;
  }

  static double quaternionToYaw(const geometry_msgs::msg::Quaternion& q)
  {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    if (cloud->size() < static_cast<size_t>(min_cluster_size_)) return;

    double robot_x = 0, robot_y = 0, yaw = 0;
    bool have_pose = false;
    {
      std::lock_guard<std::mutex> lock(pose_mtx_);
      have_pose = pose_received_;
      if (have_pose) {
        robot_x = current_pose_.pose.position.x;
        robot_y = current_pose_.pose.position.y;
        yaw = quaternionToYaw(current_pose_.pose.orientation);
      }
    }

    // Transform all points to map frame before clustering
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_map(new pcl::PointCloud<pcl::PointXYZ>);
    if (have_pose) {
      double cos_y = std::cos(yaw), sin_y = std::sin(yaw);
      cloud_map->resize(cloud->size());
      for (size_t i = 0; i < cloud->size(); ++i) {
        const auto& p = (*cloud)[i];
        (*cloud_map)[i].x = robot_x + p.x * cos_y - p.y * sin_y;
        (*cloud_map)[i].y = robot_y + p.x * sin_y + p.y * cos_y;
        (*cloud_map)[i].z = p.z;
      }
    } else {
      cloud_map = cloud;
    }

    auto clusters = euclideanClustering(cloud_map);

    drive_msgs::msg::DetectedObjectArray obj_array;
    obj_array.header.stamp = msg->header.stamp;
    obj_array.header.frame_id = have_pose ? "map" : msg->header.frame_id;

    visualization_msgs::msg::MarkerArray marker_array;

    visualization_msgs::msg::Marker clear_marker;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_marker);

    uint32_t obj_id = 0;
    for (const auto& cluster_indices : clusters) {
      if (static_cast<int>(cluster_indices.size()) < min_cluster_size_ ||
          static_cast<int>(cluster_indices.size()) > max_cluster_size_) {
        continue;
      }

      double min_x = std::numeric_limits<double>::max();
      double min_y = std::numeric_limits<double>::max();
      double min_z = std::numeric_limits<double>::max();
      double max_x = std::numeric_limits<double>::lowest();
      double max_y = std::numeric_limits<double>::lowest();
      double max_z = std::numeric_limits<double>::lowest();

      for (int idx : cluster_indices) {
        const auto& p = (*cloud_map)[idx];
        min_x = std::min(min_x, (double)p.x);
        min_y = std::min(min_y, (double)p.y);
        min_z = std::min(min_z, (double)p.z);
        max_x = std::max(max_x, (double)p.x);
        max_y = std::max(max_y, (double)p.y);
        max_z = std::max(max_z, (double)p.z);
      }

      double cx = (min_x + max_x) / 2.0;
      double cy = (min_y + max_y) / 2.0;
      double cz = (min_z + max_z) / 2.0;
      double dx = max_x - min_x;
      double dy = max_y - min_y;
      double dz = max_z - min_z;

      drive_msgs::msg::DetectedObject obj;
      obj.header = obj_array.header;
      obj.id = obj_id;
      obj.position.x = cx;
      obj.position.y = cy;
      obj.position.z = cz;
      obj.dimensions.x = dx;
      obj.dimensions.y = dy;
      obj.dimensions.z = dz;
      obj_array.objects.push_back(obj);

      visualization_msgs::msg::Marker marker;
      marker.header = obj_array.header;
      marker.ns = "obstacles";
      marker.id = obj_id;
      marker.type = visualization_msgs::msg::Marker::CUBE;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.position.x = cx;
      marker.pose.position.y = cy;
      marker.pose.position.z = cz;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = std::max(dx, 0.1);
      marker.scale.y = std::max(dy, 0.1);
      marker.scale.z = std::max(dz, 0.1);
      marker.color.r = 1.0;
      marker.color.g = 0.0;
      marker.color.b = 0.0;
      marker.color.a = 0.5;
      marker.lifetime = rclcpp::Duration::from_seconds(0.5);
      marker_array.markers.push_back(marker);

      ++obj_id;
    }

    pub_objects_->publish(obj_array);
    pub_markers_->publish(marker_array);
  }

  // Self-implemented BFS-based Euclidean clustering
  std::vector<std::vector<int>> euclideanClustering(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
  {
    const int n = static_cast<int>(cloud->size());
    std::vector<bool> visited(n, false);
    std::vector<std::vector<int>> clusters;

    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    kdtree.setInputCloud(cloud);

    for (int i = 0; i < n; ++i) {
      if (visited[i]) continue;

      std::vector<int> cluster;
      std::queue<int> bfs_queue;
      bfs_queue.push(i);
      visited[i] = true;

      bool oversized = false;
      while (!bfs_queue.empty()) {
        int current = bfs_queue.front();
        bfs_queue.pop();
        cluster.push_back(current);

        if (static_cast<int>(cluster.size()) > max_cluster_size_) {
          oversized = true;
          break;
        }

        std::vector<int> neighbors;
        std::vector<float> distances;
        kdtree.radiusSearch((*cloud)[current], cluster_tolerance_,
                           neighbors, distances);

        for (int neighbor_idx : neighbors) {
          if (!visited[neighbor_idx]) {
            visited[neighbor_idx] = true;
            bfs_queue.push(neighbor_idx);
          }
        }
      }

      if (oversized) {
        while (!bfs_queue.empty()) {
          cluster.push_back(bfs_queue.front());
          bfs_queue.pop();
        }
      }

      clusters.push_back(std::move(cluster));
    }

    return clusters;
  }

  geometry_msgs::msg::PoseStamped current_pose_;
  bool pose_received_;
  std::mutex pose_mtx_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Publisher<drive_msgs::msg::DetectedObjectArray>::SharedPtr pub_objects_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;

  double cluster_tolerance_;
  int min_cluster_size_;
  int max_cluster_size_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleDetector>());
  rclcpp::shutdown();
  return 0;
}
