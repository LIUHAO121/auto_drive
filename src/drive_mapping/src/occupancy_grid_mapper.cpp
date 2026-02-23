#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <drive_msgs/srv/save_map.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <vector>
#include <mutex>
#include <fstream>
#include <algorithm>

class OccupancyGridMapper : public rclcpp::Node
{
public:
  OccupancyGridMapper() : Node("occupancy_grid_mapper"), pose_received_(false)
  {
    this->declare_parameter("resolution", 0.1);
    this->declare_parameter("width", 200.0);
    this->declare_parameter("height", 200.0);
    this->declare_parameter("log_odds_hit", 1.7);
    this->declare_parameter("log_odds_miss", 0.4);
    this->declare_parameter("log_odds_max", 5.0);
    this->declare_parameter("log_odds_min", -5.0);
    this->declare_parameter("publish_rate", 0.2);
    this->declare_parameter("pcd_voxel_size", 0.1);
    this->declare_parameter("use_odom", false);
    this->declare_parameter("keyframe_dist", 0.3);
    this->declare_parameter("keyframe_angle", 0.1);
    this->declare_parameter("sensor_height", 0.55);
    this->declare_parameter("obstacle_z_min", 0.65);
    this->declare_parameter("obstacle_z_max", 2.5);

    resolution_ = this->get_parameter("resolution").as_double();
    width_ = this->get_parameter("width").as_double();
    height_ = this->get_parameter("height").as_double();
    log_hit_ = this->get_parameter("log_odds_hit").as_double();
    log_miss_ = this->get_parameter("log_odds_miss").as_double();
    log_max_ = this->get_parameter("log_odds_max").as_double();
    log_min_ = this->get_parameter("log_odds_min").as_double();
    pcd_voxel_size_ = this->get_parameter("pcd_voxel_size").as_double();
    keyframe_dist_ = this->get_parameter("keyframe_dist").as_double();
    keyframe_angle_ = this->get_parameter("keyframe_angle").as_double();
    sensor_height_ = this->get_parameter("sensor_height").as_double();
    obstacle_z_min_ = this->get_parameter("obstacle_z_min").as_double();
    obstacle_z_max_ = this->get_parameter("obstacle_z_max").as_double();

    grid_w_ = static_cast<int>(width_ / resolution_);
    grid_h_ = static_cast<int>(height_ / resolution_);
    origin_x_ = -width_ / 2.0;
    origin_y_ = -height_ / 2.0;

    use_odom_ = this->get_parameter("use_odom").as_bool();

    log_odds_map_.resize(grid_w_ * grid_h_, 0.0);
    global_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>);

    sub_cloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/sensing/no_ground_points", rclcpp::SensorDataQoS(),
      std::bind(&OccupancyGridMapper::cloudCallback, this, std::placeholders::_1));

    if (use_odom_) {
      sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        std::bind(&OccupancyGridMapper::odomCallback, this, std::placeholders::_1));
      RCLCPP_INFO(this->get_logger(), "Using /odom for mapping");
    } else {
      sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/localization/vehicle_pose", 10,
        std::bind(&OccupancyGridMapper::poseCallback, this, std::placeholders::_1));
      RCLCPP_INFO(this->get_logger(), "Using /localization/vehicle_pose for mapping");
    }

    pub_map_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local());

    pub_pcd_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/map/pointcloud", rclcpp::QoS(1).transient_local());

    save_srv_ = this->create_service<drive_msgs::srv::SaveMap>(
      "/mapping/save_map",
      std::bind(&OccupancyGridMapper::saveMapCallback, this,
                std::placeholders::_1, std::placeholders::_2));

    double pub_rate = this->get_parameter("publish_rate").as_double();
    pub_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / pub_rate)),
      std::bind(&OccupancyGridMapper::publishAll, this));

    RCLCPP_INFO(this->get_logger(),
                "Mapper: grid %dx%d res=%.2f, PCD voxel=%.2f, keyframe(%.2fm, %.2frad), "
                "z_filter=[%.2f, %.2f]",
                grid_w_, grid_h_, resolution_, pcd_voxel_size_,
                keyframe_dist_, keyframe_angle_,
                obstacle_z_min_, obstacle_z_max_);
  }

private:
  void updatePose(double x, double y, double z,
                  double qx, double qy, double qz, double qw)
  {
    current_x_ = x;
    current_y_ = y;
    current_z_ = z;
    current_quat_ = Eigen::Quaterniond(qw, qx, qy, qz).normalized();
    current_yaw_ = std::atan2(2.0 * (qw * qz + qx * qy),
                              1.0 - 2.0 * (qy * qy + qz * qz));
    pose_received_ = true;
  }

  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    const auto& o = msg->pose.orientation;
    updatePose(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
               o.x, o.y, o.z, o.w);
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    const auto& o = msg->pose.pose.orientation;
    updatePose(msg->pose.pose.position.x, msg->pose.pose.position.y,
               msg->pose.pose.position.z, o.x, o.y, o.z, o.w);
  }

  bool isKeyframe()
  {
    double dx = current_x_ - last_kf_x_;
    double dy = current_y_ - last_kf_y_;
    double dist = std::sqrt(dx * dx + dy * dy);
    double dyaw = std::abs(current_yaw_ - last_kf_yaw_);
    if (dyaw > M_PI) dyaw = 2.0 * M_PI - dyaw;

    return dist >= keyframe_dist_ || dyaw >= keyframe_angle_;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!pose_received_) return;

    if (keyframe_initialized_ && !isKeyframe()) return;

    last_kf_x_ = current_x_;
    last_kf_y_ = current_y_;
    last_kf_yaw_ = current_yaw_;
    keyframe_initialized_ = true;

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);

    Eigen::Vector3d t_base(current_x_, current_y_, current_z_);
    Eigen::Matrix3d R_base = current_quat_.toRotationMatrix();
    Eigen::Vector3d t_sensor(0.0, 0.0, sensor_height_);

    int robot_gx, robot_gy;
    worldToGrid(current_x_, current_y_, robot_gx, robot_gy);

    for (const auto& p : *cloud) {
      Eigen::Vector3d pt_sensor(p.x, p.y, p.z);
      Eigen::Vector3d pt_world = R_base * (t_sensor + pt_sensor) + t_base;

      double wz = pt_world.z();
      if (wz < obstacle_z_min_ || wz > obstacle_z_max_) continue;

      global_cloud_->push_back(pcl::PointXYZ(
        static_cast<float>(pt_world.x()),
        static_cast<float>(pt_world.y()),
        static_cast<float>(pt_world.z())));

      int hit_gx, hit_gy;
      worldToGrid(pt_world.x(), pt_world.y(), hit_gx, hit_gy);
      if (!isInGrid(hit_gx, hit_gy)) continue;

      bresenhamRay(robot_gx, robot_gy, hit_gx, hit_gy);
      int idx = hit_gy * grid_w_ + hit_gx;
      log_odds_map_[idx] = std::min(log_odds_map_[idx] + log_hit_, log_max_);
    }

    cloud_count_++;
    if (cloud_count_ % 30 == 0) {
      downsampleGlobalCloud();
    }

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Keyframes: %d, PCD points: %zu", cloud_count_, global_cloud_->size());
  }

  void downsampleGlobalCloud()
  {
    if (global_cloud_->empty()) return;

    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(global_cloud_);
    vg.setLeafSize(pcd_voxel_size_, pcd_voxel_size_, pcd_voxel_size_);
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
    vg.filter(*filtered);
    global_cloud_ = filtered;
  }

  void bresenhamRay(int x0, int y0, int x1, int y1)
  {
    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;
    int cx = x0, cy = y0;

    while (true) {
      if (cx == x1 && cy == y1) break;
      if (isInGrid(cx, cy)) {
        int idx = cy * grid_w_ + cx;
        log_odds_map_[idx] = std::max(log_odds_map_[idx] - log_miss_, log_min_);
      }
      int e2 = 2 * err;
      if (e2 > -dy) { err -= dy; cx += sx; }
      if (e2 < dx) { err += dx; cy += sy; }
    }
  }

  void publishAll()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    publishOccupancyGrid();
    publishPointCloud();
  }

  void publishOccupancyGrid()
  {
    nav_msgs::msg::OccupancyGrid map_msg;
    map_msg.header.stamp = this->now();
    map_msg.header.frame_id = "map";
    map_msg.info.resolution = resolution_;
    map_msg.info.width = grid_w_;
    map_msg.info.height = grid_h_;
    map_msg.info.origin.position.x = origin_x_;
    map_msg.info.origin.position.y = origin_y_;
    map_msg.info.origin.orientation.w = 1.0;

    map_msg.data.resize(grid_w_ * grid_h_);
    for (int i = 0; i < grid_w_ * grid_h_; ++i) {
      double prob = 1.0 / (1.0 + std::exp(-log_odds_map_[i]));
      if (log_odds_map_[i] > 0.5) {
        map_msg.data[i] = static_cast<int8_t>(prob * 100);
      } else if (log_odds_map_[i] < -0.5) {
        map_msg.data[i] = 0;
      } else {
        map_msg.data[i] = -1;
      }
    }
    pub_map_->publish(map_msg);
  }

  void publishPointCloud()
  {
    if (global_cloud_->empty()) return;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(*global_cloud_, cloud_msg);
    cloud_msg.header.stamp = this->now();
    cloud_msg.header.frame_id = "map";
    pub_pcd_->publish(cloud_msg);
  }

  void saveMapCallback(
    const drive_msgs::srv::SaveMap::Request::SharedPtr request,
    drive_msgs::srv::SaveMap::Response::SharedPtr response)
  {
    std::lock_guard<std::mutex> lock(mtx_);

    std::string base_path = request->map_path;

    downsampleGlobalCloud();

    std::string pcd_path = base_path + ".pcd";
    if (global_cloud_->empty()) {
      response->success = false;
      response->message = "No points accumulated yet";
      return;
    }

    if (pcl::io::savePCDFileBinary(pcd_path, *global_cloud_) != 0) {
      response->success = false;
      response->message = "Failed to save PCD: " + pcd_path;
      return;
    }

    RCLCPP_INFO(this->get_logger(), "PCD saved: %s (%zu points)",
                pcd_path.c_str(), global_cloud_->size());

    std::string pgm_path = base_path + ".pgm";
    std::ofstream pgm(pgm_path, std::ios::binary);
    if (pgm.is_open()) {
      pgm << "P5\n" << grid_w_ << " " << grid_h_ << "\n255\n";
      for (int j = grid_h_ - 1; j >= 0; --j) {
        for (int i = 0; i < grid_w_; ++i) {
          int idx = j * grid_w_ + i;
          double prob = 1.0 / (1.0 + std::exp(-log_odds_map_[idx]));
          uint8_t pixel;
          if (log_odds_map_[idx] > 0.5) {
            pixel = static_cast<uint8_t>((1.0 - prob) * 254);
          } else if (log_odds_map_[idx] < -0.5) {
            pixel = 254;
          } else {
            pixel = 205;
          }
          pgm.write(reinterpret_cast<char*>(&pixel), 1);
        }
      }
      pgm.close();

      std::string yaml_path = base_path + ".yaml";
      std::ofstream yaml(yaml_path);
      std::string pgm_filename = pgm_path.substr(pgm_path.find_last_of('/') + 1);
      yaml << "image: " << pgm_filename << "\n";
      yaml << "resolution: " << resolution_ << "\n";
      yaml << "origin: [" << origin_x_ << ", " << origin_y_ << ", 0.0]\n";
      yaml << "negate: 0\n";
      yaml << "occupied_thresh: 0.65\n";
      yaml << "free_thresh: 0.196\n";
      yaml.close();
    }

    response->success = true;
    response->message = "Map saved: " + pcd_path;
    RCLCPP_INFO(this->get_logger(), "Map saved to %s (.pcd + .pgm + .yaml)",
                base_path.c_str());
  }

  void worldToGrid(double wx, double wy, int& gx, int& gy) const
  {
    gx = static_cast<int>((wx - origin_x_) / resolution_);
    gy = static_cast<int>((wy - origin_y_) / resolution_);
  }

  bool isInGrid(int gx, int gy) const
  {
    return gx >= 0 && gx < grid_w_ && gy >= 0 && gy < grid_h_;
  }

  double resolution_;
  double width_, height_;
  double log_hit_, log_miss_, log_max_, log_min_;
  double pcd_voxel_size_;
  double keyframe_dist_, keyframe_angle_;
  double sensor_height_;
  double obstacle_z_min_, obstacle_z_max_;
  int grid_w_, grid_h_;
  double origin_x_, origin_y_;
  int cloud_count_ = 0;

  bool use_odom_;
  bool keyframe_initialized_ = false;
  double last_kf_x_ = 0.0, last_kf_y_ = 0.0, last_kf_yaw_ = 0.0;

  std::vector<double> log_odds_map_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr global_cloud_;
  double current_x_ = 0.0, current_y_ = 0.0, current_z_ = 0.0, current_yaw_ = 0.0;
  Eigen::Quaterniond current_quat_ = Eigen::Quaterniond::Identity();
  bool pose_received_;
  std::mutex mtx_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_map_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcd_;
  rclcpp::Service<drive_msgs::srv::SaveMap>::SharedPtr save_srv_;
  rclcpp::TimerBase::SharedPtr pub_timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OccupancyGridMapper>());
  rclcpp::shutdown();
  return 0;
}
