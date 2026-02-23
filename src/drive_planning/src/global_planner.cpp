#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <drive_msgs/msg/waypoint.hpp>
#include <drive_msgs/msg/waypoint_array.hpp>
#include <cmath>
#include <vector>
#include <queue>
#include <unordered_set>
#include <algorithm>
#include <mutex>
#include <functional>

class GlobalPlanner : public rclcpp::Node
{
public:
  GlobalPlanner() : Node("global_planner"),
    map_received_(false), pose_received_(false)
  {
    this->declare_parameter("inflation_radius", 0.6);
    this->declare_parameter("smooth_window", 5);
    this->declare_parameter("target_speed", 2.0);

    inflation_radius_ = this->get_parameter("inflation_radius").as_double();
    smooth_window_ = this->get_parameter("smooth_window").as_int();
    target_speed_ = this->get_parameter("target_speed").as_double();

    sub_map_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local(),
      std::bind(&GlobalPlanner::mapCallback, this, std::placeholders::_1));

    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/localization/vehicle_pose", 10,
      std::bind(&GlobalPlanner::poseCallback, this, std::placeholders::_1));

    sub_goal_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/planning/goal", 10,
      std::bind(&GlobalPlanner::goalCallback, this, std::placeholders::_1));

    // Also listen to /goal_pose from RViz
    sub_goal_rviz_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 10,
      std::bind(&GlobalPlanner::goalCallback, this, std::placeholders::_1));

    pub_path_ = this->create_publisher<drive_msgs::msg::WaypointArray>(
      "/planning/global_path", 10);
    pub_path_marker_ = this->create_publisher<visualization_msgs::msg::Marker>(
      "/planning/path_marker", 10);

    RCLCPP_INFO(this->get_logger(), "Global planner initialized");
  }

private:
  struct Cell {
    int x, y;
    double g, h;
    int parent_idx;

    double f() const { return g + h; }
  };

  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    bool need_rebuild = !map_received_ ||
                        map_.info.width != msg->info.width ||
                        map_.info.height != msg->info.height ||
                        std::abs(map_.info.resolution - msg->info.resolution) > 1e-6;
    map_ = *msg;
    map_received_ = true;

    if (need_rebuild) {
      buildInflatedMap();
      int total = map_.info.width * map_.info.height;
      int occ = 0, inflated = 0;
      for (int i = 0; i < total; ++i) {
        if (map_.data[i] > 50) occ++;
        if (inflated_map_[i]) inflated++;
      }
      RCLCPP_INFO(this->get_logger(),
        "Map %dx%d (res=%.2f): raw_occupied=%d, after_inflation=%d, free=%d (%.1f%%)",
        map_.info.width, map_.info.height, map_.info.resolution,
        occ, inflated, total - inflated, 100.0 * (total - inflated) / total);
    }
  }

  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    current_pose_ = *msg;
    pose_received_ = true;
  }

  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!map_received_ || !pose_received_) {
      RCLCPP_WARN(this->get_logger(), "Map or pose not yet received");
      return;
    }

    double sx = current_pose_.pose.position.x;
    double sy = current_pose_.pose.position.y;
    double gx = msg->pose.position.x;
    double gy = msg->pose.position.y;

    double res = map_.info.resolution;
    double ox = map_.info.origin.position.x;
    double oy = map_.info.origin.position.y;
    int sxi = static_cast<int>((sx - ox) / res);
    int syi = static_cast<int>((sy - oy) / res);
    int gxi = static_cast<int>((gx - ox) / res);
    int gyi = static_cast<int>((gy - oy) / res);

    RCLCPP_INFO(this->get_logger(),
      "Start(%.2f,%.2f)->grid(%d,%d), Goal(%.2f,%.2f)->grid(%d,%d), map %dx%d",
      sx, sy, sxi, syi, gx, gy, gxi, gyi,
      map_.info.width, map_.info.height);

    auto path = planAStar(sx, sy, gx, gy);

    if (path.empty()) {
      RCLCPP_WARN(this->get_logger(), "No path found!");
      return;
    }

    // Smooth path
    auto smoothed = smoothPath(path);

    // Publish path
    drive_msgs::msg::WaypointArray wp_array;
    wp_array.header.stamp = this->now();
    wp_array.header.frame_id = "map";

    for (const auto& [px, py] : smoothed) {
      drive_msgs::msg::Waypoint wp;
      wp.pose.header.stamp = this->now();
      wp.pose.header.frame_id = "map";
      wp.pose.pose.position.x = px;
      wp.pose.pose.position.y = py;
      wp.pose.pose.position.z = 0.0;
      wp.pose.pose.orientation.w = 1.0;
      wp.target_speed = target_speed_;
      wp_array.waypoints.push_back(wp);
    }

    // Slow down near goal
    if (wp_array.waypoints.size() > 5) {
      for (size_t i = wp_array.waypoints.size() - 5; i < wp_array.waypoints.size(); ++i) {
        double ratio = static_cast<double>(wp_array.waypoints.size() - i) / 5.0;
        wp_array.waypoints[i].target_speed = target_speed_ * ratio;
      }
    }
    if (!wp_array.waypoints.empty()) {
      wp_array.waypoints.back().target_speed = 0.0;
    }

    pub_path_->publish(wp_array);
    publishPathMarker(smoothed);

    RCLCPP_INFO(this->get_logger(), "Path published with %zu waypoints",
                wp_array.waypoints.size());
  }

  void buildInflatedMap()
  {
    int w = map_.info.width;
    int h = map_.info.height;
    double res = map_.info.resolution;
    int inflate_cells = static_cast<int>(std::ceil(inflation_radius_ / res));

    inflated_map_.assign(w * h, false);

    for (int j = 0; j < h; ++j) {
      for (int i = 0; i < w; ++i) {
        if (map_.data[j * w + i] > 50) {
          // Inflate around this occupied cell
          for (int dj = -inflate_cells; dj <= inflate_cells; ++dj) {
            for (int di = -inflate_cells; di <= inflate_cells; ++di) {
              int ni = i + di;
              int nj = j + dj;
              if (ni >= 0 && ni < w && nj >= 0 && nj < h) {
                double dist = std::sqrt(di * di + dj * dj) * res;
                if (dist <= inflation_radius_) {
                  inflated_map_[nj * w + ni] = true;
                }
              }
            }
          }
        }
      }
    }
  }

  // Self-implemented A* path planning
  std::vector<std::pair<double, double>> planAStar(
    double sx, double sy, double gx, double gy)
  {
    int w = map_.info.width;
    int h = map_.info.height;
    double res = map_.info.resolution;
    double ox = map_.info.origin.position.x;
    double oy = map_.info.origin.position.y;

    auto worldToGrid = [&](double wx, double wy, int& gxi, int& gyi) {
      gxi = static_cast<int>((wx - ox) / res);
      gyi = static_cast<int>((wy - oy) / res);
    };

    auto gridToWorld = [&](int gxi, int gyi, double& wx, double& wy) {
      wx = ox + (gxi + 0.5) * res;
      wy = oy + (gyi + 0.5) * res;
    };

    int start_x, start_y, goal_x, goal_y;
    worldToGrid(sx, sy, start_x, start_y);
    worldToGrid(gx, gy, goal_x, goal_y);

    // Bounds check
    auto inBounds = [&](int x, int y) {
      return x >= 0 && x < w && y >= 0 && y < h;
    };

    if (!inBounds(start_x, start_y) || !inBounds(goal_x, goal_y)) {
      return {};
    }

    if (inflated_map_[start_y * w + start_x]) {
      RCLCPP_WARN(this->get_logger(),
        "Start (%d,%d) is inside inflated obstacle — clearing neighborhood", start_x, start_y);
      // Clear a small neighborhood around start to allow planning
      for (int dj = -2; dj <= 2; ++dj) {
        for (int di = -2; di <= 2; ++di) {
          int ni = start_x + di, nj = start_y + dj;
          if (ni >= 0 && ni < w && nj >= 0 && nj < h) {
            inflated_map_[nj * w + ni] = false;
          }
        }
      }
    }

    if (inflated_map_[goal_y * w + goal_x]) {
      RCLCPP_WARN(this->get_logger(),
        "Goal (%d,%d) is inside inflated obstacle — clearing neighborhood", goal_x, goal_y);
      for (int dj = -2; dj <= 2; ++dj) {
        for (int di = -2; di <= 2; ++di) {
          int ni = goal_x + di, nj = goal_y + dj;
          if (ni >= 0 && ni < w && nj >= 0 && nj < h) {
            inflated_map_[nj * w + ni] = false;
          }
        }
      }
    }

    // 8-connectivity directions: dx, dy, cost
    const int dx[] = {1, -1, 0, 0, 1, -1, 1, -1};
    const int dy[] = {0, 0, 1, -1, 1, -1, -1, 1};
    const double dcost[] = {1.0, 1.0, 1.0, 1.0, 1.414, 1.414, 1.414, 1.414};

    std::vector<double> g_score(w * h, std::numeric_limits<double>::max());
    std::vector<int> parent(w * h, -1);
    std::vector<bool> closed(w * h, false);

    auto heuristic = [&](int x, int y) -> double {
      return std::sqrt(std::pow(x - goal_x, 2) + std::pow(y - goal_y, 2));
    };

    // Priority queue: (f_score, index)
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> open;

    int start_idx = start_y * w + start_x;
    g_score[start_idx] = 0.0;
    open.push({heuristic(start_x, start_y), start_idx});

    int goal_idx = goal_y * w + goal_x;

    while (!open.empty()) {
      auto [f, current] = open.top();
      open.pop();

      if (current == goal_idx) break;
      if (closed[current]) continue;
      closed[current] = true;

      int cx = current % w;
      int cy = current / w;

      for (int d = 0; d < 8; ++d) {
        int nx = cx + dx[d];
        int ny = cy + dy[d];

        if (!inBounds(nx, ny)) continue;

        int nidx = ny * w + nx;
        if (closed[nidx] || inflated_map_[nidx]) continue;

        double new_g = g_score[current] + dcost[d];
        if (new_g < g_score[nidx]) {
          g_score[nidx] = new_g;
          parent[nidx] = current;
          open.push({new_g + heuristic(nx, ny), nidx});
        }
      }
    }

    // Reconstruct path
    if (parent[goal_idx] == -1 && start_idx != goal_idx) {
      return {};
    }

    std::vector<std::pair<double, double>> path;
    int current = goal_idx;
    while (current != -1) {
      int cx = current % w;
      int cy = current / w;
      double wx, wy;
      gridToWorld(cx, cy, wx, wy);
      path.push_back({wx, wy});
      current = parent[current];
    }

    std::reverse(path.begin(), path.end());
    return path;
  }

  // Path smoothing using moving average
  std::vector<std::pair<double, double>> smoothPath(
    const std::vector<std::pair<double, double>>& path)
  {
    if (static_cast<int>(path.size()) <= smooth_window_) return path;

    std::vector<std::pair<double, double>> smoothed;
    smoothed.push_back(path.front());

    int half = smooth_window_ / 2;
    for (size_t i = 1; i < path.size() - 1; ++i) {
      double avg_x = 0.0, avg_y = 0.0;
      int count = 0;
      for (int j = -half; j <= half; ++j) {
        int idx = static_cast<int>(i) + j;
        if (idx >= 0 && idx < static_cast<int>(path.size())) {
          avg_x += path[idx].first;
          avg_y += path[idx].second;
          ++count;
        }
      }
      smoothed.push_back({avg_x / count, avg_y / count});
    }

    smoothed.push_back(path.back());
    return smoothed;
  }

  void publishPathMarker(const std::vector<std::pair<double, double>>& path)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = this->now();
    marker.header.frame_id = "map";
    marker.ns = "global_path";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.1;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;
    marker.color.a = 1.0;

    for (const auto& [px, py] : path) {
      geometry_msgs::msg::Point p;
      p.x = px;
      p.y = py;
      p.z = 0.1;
      marker.points.push_back(p);
    }

    pub_path_marker_->publish(marker);
  }

  nav_msgs::msg::OccupancyGrid map_;
  std::vector<bool> inflated_map_;
  geometry_msgs::msg::PoseStamped current_pose_;
  bool map_received_;
  bool pose_received_;
  double inflation_radius_;
  int smooth_window_;
  double target_speed_;
  std::mutex mtx_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_rviz_;
  rclcpp::Publisher<drive_msgs::msg::WaypointArray>::SharedPtr pub_path_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_path_marker_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GlobalPlanner>());
  rclcpp::shutdown();
  return 0;
}
