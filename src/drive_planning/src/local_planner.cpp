#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <drive_msgs/msg/waypoint.hpp>
#include <drive_msgs/msg/waypoint_array.hpp>
#include <drive_msgs/msg/detected_object.hpp>
#include <drive_msgs/msg/detected_object_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <cmath>
#include <vector>
#include <mutex>

class LocalPlanner : public rclcpp::Node
{
public:
  LocalPlanner() : Node("local_planner"), path_received_(false), pose_received_(false)
  {
    this->declare_parameter("lookahead_distance", 10.0);
    this->declare_parameter("normal_speed", 2.0);
    this->declare_parameter("curve_speed", 1.0);
    this->declare_parameter("obstacle_check_radius", 0.4);
    this->declare_parameter("stop_distance", 1.5);
    this->declare_parameter("curvature_threshold", 0.2);
    this->declare_parameter("corridor_width", 1.2);

    lookahead_ = this->get_parameter("lookahead_distance").as_double();
    normal_speed_ = this->get_parameter("normal_speed").as_double();
    curve_speed_ = this->get_parameter("curve_speed").as_double();
    obstacle_radius_ = this->get_parameter("obstacle_check_radius").as_double();
    stop_distance_ = this->get_parameter("stop_distance").as_double();
    curvature_thresh_ = this->get_parameter("curvature_threshold").as_double();
    corridor_width_ = this->get_parameter("corridor_width").as_double();

    sub_global_ = this->create_subscription<drive_msgs::msg::WaypointArray>(
      "/planning/global_path", 10,
      std::bind(&LocalPlanner::globalPathCallback, this, std::placeholders::_1));

    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/localization/vehicle_pose", 10,
      std::bind(&LocalPlanner::poseCallback, this, std::placeholders::_1));

    sub_objects_ = this->create_subscription<drive_msgs::msg::DetectedObjectArray>(
      "/perception/detected_objects", 10,
      std::bind(&LocalPlanner::objectsCallback, this, std::placeholders::_1));

    sub_cloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/sensing/no_ground_points", rclcpp::SensorDataQoS(),
      std::bind(&LocalPlanner::cloudCallback, this, std::placeholders::_1));

    pub_trajectory_ = this->create_publisher<drive_msgs::msg::WaypointArray>(
      "/planning/local_trajectory", 10);
    pub_marker_ = this->create_publisher<visualization_msgs::msg::Marker>(
      "/planning/local_trajectory_marker", 10);

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&LocalPlanner::planLocal, this));

    RCLCPP_INFO(this->get_logger(), "Local planner initialized");
  }

private:
  void globalPathCallback(const drive_msgs::msg::WaypointArray::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    global_path_ = *msg;
    path_received_ = true;
    current_wp_idx_ = 0;
  }

  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    current_pose_ = *msg;
    pose_received_ = true;
  }

  void objectsCallback(const drive_msgs::msg::DetectedObjectArray::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    detected_objects_ = *msg;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!pose_received_) return;

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    double px = current_pose_.pose.position.x;
    double py = current_pose_.pose.position.y;
    double yaw = std::atan2(
      2.0 * (current_pose_.pose.orientation.w * current_pose_.pose.orientation.z +
             current_pose_.pose.orientation.x * current_pose_.pose.orientation.y),
      1.0 - 2.0 * (current_pose_.pose.orientation.y * current_pose_.pose.orientation.y +
                    current_pose_.pose.orientation.z * current_pose_.pose.orientation.z));
    double cos_y = std::cos(yaw), sin_y = std::sin(yaw);

    obstacle_points_.clear();
    obstacle_points_.reserve(cloud->size());
    for (const auto& p : *cloud) {
      double mx = px + p.x * cos_y - p.y * sin_y;
      double my = py + p.x * sin_y + p.y * cos_y;
      obstacle_points_.push_back({mx, my});
    }
    cloud_received_ = true;
  }

  void planLocal()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!path_received_ || !pose_received_) return;
    if (global_path_.waypoints.empty()) return;

    double px = current_pose_.pose.position.x;
    double py = current_pose_.pose.position.y;

    // Filter obstacle points to trajectory corridor
    updateCorridorObstacles();

    // Find nearest waypoint
    double min_dist = std::numeric_limits<double>::max();
    size_t nearest_idx = current_wp_idx_;
    for (size_t i = current_wp_idx_; i < global_path_.waypoints.size(); ++i) {
      double dx = global_path_.waypoints[i].pose.pose.position.x - px;
      double dy = global_path_.waypoints[i].pose.pose.position.y - py;
      double d = std::sqrt(dx * dx + dy * dy);
      if (d < min_dist) {
        min_dist = d;
        nearest_idx = i;
      }
    }
    current_wp_idx_ = nearest_idx;

    // Extract local segment from current to lookahead distance
    drive_msgs::msg::WaypointArray local_traj;
    local_traj.header.stamp = this->now();
    local_traj.header.frame_id = "map";

    double accumulated_dist = 0.0;
    for (size_t i = nearest_idx; i < global_path_.waypoints.size(); ++i) {
      if (i > nearest_idx) {
        double dx = global_path_.waypoints[i].pose.pose.position.x -
                    global_path_.waypoints[i-1].pose.pose.position.x;
        double dy = global_path_.waypoints[i].pose.pose.position.y -
                    global_path_.waypoints[i-1].pose.pose.position.y;
        accumulated_dist += std::sqrt(dx * dx + dy * dy);
      }

      if (accumulated_dist > lookahead_) break;

      auto wp = global_path_.waypoints[i];

      // Compute local curvature
      double curvature = computeCurvature(i);
      if (curvature > curvature_thresh_) {
        wp.target_speed = std::min(wp.target_speed, curve_speed_);
      }

      // Check for obstacles: stop if too close, slow down within stop_distance_
      double obs_dist = nearestObstacleDistance(wp);
      if (obs_dist < obstacle_radius_) {
        wp.target_speed = 0.0;
        local_traj.waypoints.push_back(wp);
        break;
      } else if (obs_dist < stop_distance_) {
        double slow_factor = (obs_dist - obstacle_radius_) /
                             (stop_distance_ - obstacle_radius_);
        wp.target_speed = std::min(wp.target_speed, wp.target_speed * slow_factor);
      }

      local_traj.waypoints.push_back(wp);
    }

    // Check if reached goal
    if (!global_path_.waypoints.empty()) {
      double dx = global_path_.waypoints.back().pose.pose.position.x - px;
      double dy = global_path_.waypoints.back().pose.pose.position.y - py;
      if (std::sqrt(dx * dx + dy * dy) < 0.5) {
        local_traj.waypoints.clear();
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Goal reached!");
      }
    }

    pub_trajectory_->publish(local_traj);
    publishTrajectoryMarker(local_traj);
  }

  double computeCurvature(size_t idx)
  {
    if (idx == 0 || idx >= global_path_.waypoints.size() - 1) return 0.0;

    double x0 = global_path_.waypoints[idx-1].pose.pose.position.x;
    double y0 = global_path_.waypoints[idx-1].pose.pose.position.y;
    double x1 = global_path_.waypoints[idx].pose.pose.position.x;
    double y1 = global_path_.waypoints[idx].pose.pose.position.y;
    double x2 = global_path_.waypoints[idx+1].pose.pose.position.x;
    double y2 = global_path_.waypoints[idx+1].pose.pose.position.y;

    // Menger curvature: 4*area / (|p0p1|*|p1p2|*|p0p2|)
    double area = std::abs((x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)) / 2.0;
    double d01 = std::sqrt((x1-x0)*(x1-x0) + (y1-y0)*(y1-y0));
    double d12 = std::sqrt((x2-x1)*(x2-x1) + (y2-y1)*(y2-y1));
    double d02 = std::sqrt((x2-x0)*(x2-x0) + (y2-y0)*(y2-y0));

    double denom = d01 * d12 * d02;
    if (denom < 1e-6) return 0.0;

    return 4.0 * area / denom;
  }

  // Check if any obstacle point is too close to the trajectory segment
  // near the given waypoint. Only considers points within the corridor.
  double nearestObstacleDistance(const drive_msgs::msg::Waypoint& wp)
  {
    double min_dist = std::numeric_limits<double>::max();
    double wx = wp.pose.pose.position.x;
    double wy = wp.pose.pose.position.y;

    if (cloud_received_) {
      for (const auto& [ox, oy] : corridor_obstacle_points_) {
        double dx = wx - ox;
        double dy = wy - oy;
        double d = dx * dx + dy * dy;
        if (d < min_dist) min_dist = d;
      }
      return std::sqrt(min_dist);
    }

    for (const auto& obj : detected_objects_.objects) {
      double dx = wx - obj.position.x;
      double dy = wy - obj.position.y;
      double d = std::sqrt(dx * dx + dy * dy);
      if (d < min_dist) min_dist = d;
    }
    return min_dist;
  }

  // Filter obstacle points to only those inside the trajectory corridor
  void updateCorridorObstacles()
  {
    corridor_obstacle_points_.clear();
    if (!cloud_received_ || !path_received_ || global_path_.waypoints.size() < 2) return;

    double half_corridor = corridor_width_ / 2.0;
    double half_sq = half_corridor * half_corridor;

    for (const auto& [ox, oy] : obstacle_points_) {
      // Check distance to nearest trajectory segment
      for (size_t i = current_wp_idx_;
           i < global_path_.waypoints.size() && i < current_wp_idx_ + 30; ++i) {
        double wx = global_path_.waypoints[i].pose.pose.position.x;
        double wy = global_path_.waypoints[i].pose.pose.position.y;
        double dx = ox - wx;
        double dy = oy - wy;
        if (dx * dx + dy * dy < half_sq) {
          corridor_obstacle_points_.push_back({ox, oy});
          break;
        }
      }
    }
  }

  void publishTrajectoryMarker(const drive_msgs::msg::WaypointArray& traj)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = this->now();
    marker.header.frame_id = "map";
    marker.ns = "local_trajectory";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.15;
    marker.color.r = 0.0;
    marker.color.g = 0.5;
    marker.color.b = 1.0;
    marker.color.a = 1.0;
    marker.lifetime = rclcpp::Duration::from_seconds(0.3);

    if (traj.waypoints.size() < 2) {
      marker.action = visualization_msgs::msg::Marker::DELETE;
      pub_marker_->publish(marker);
      return;
    }

    for (const auto& wp : traj.waypoints) {
      geometry_msgs::msg::Point p;
      p.x = wp.pose.pose.position.x;
      p.y = wp.pose.pose.position.y;
      p.z = 0.15;
      marker.points.push_back(p);
    }

    pub_marker_->publish(marker);
  }

  drive_msgs::msg::WaypointArray global_path_;
  geometry_msgs::msg::PoseStamped current_pose_;
  drive_msgs::msg::DetectedObjectArray detected_objects_;
  std::vector<std::pair<double, double>> obstacle_points_;
  std::vector<std::pair<double, double>> corridor_obstacle_points_;
  bool path_received_, pose_received_;
  bool cloud_received_ = false;
  size_t current_wp_idx_ = 0;

  double lookahead_, normal_speed_, curve_speed_;
  double obstacle_radius_, stop_distance_, curvature_thresh_;
  double corridor_width_;
  std::mutex mtx_;

  rclcpp::Subscription<drive_msgs::msg::WaypointArray>::SharedPtr sub_global_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<drive_msgs::msg::DetectedObjectArray>::SharedPtr sub_objects_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Publisher<drive_msgs::msg::WaypointArray>::SharedPtr pub_trajectory_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_marker_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalPlanner>());
  rclcpp::shutdown();
  return 0;
}
