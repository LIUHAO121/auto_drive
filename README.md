# 封闭园区自动驾驶系统

基于 ROS2 Humble + Gazebo Classic + C++ 的封闭园区自动驾驶系统。

## 系统模块

| 模块 | 包名 | 核心算法 |
|------|------|---------|
| 感知前处理 | drive_sensing | 体素滤波(PCL) + RANSAC地面移除(自实现) + ROI裁剪 |
| 障碍物检测 | drive_perception | BFS欧式聚类(自实现) + AABB包围盒 |
| 定位 | drive_localization | EKF融合定位(自实现) + 2D ICP扫描匹配(自实现) |
| 建图 | drive_mapping | PCD点云地图累积 + Bresenham射线投射(自实现) + Log-Odds占据栅格(自实现) |
| 全局规划 | drive_planning | A*搜索(自实现) + 障碍物膨胀 + 移动平均路径平滑 |
| 局部规划 | drive_planning | Menger曲率计算 + 速度规划 + 障碍物碰撞检测 |
| 控制 | drive_control | Pure Pursuit横向控制(自实现) + PID纵向控制(自实现) |

## 传感器

- 3D LiDAR (VLP-16, 16线, 360°, 50m, 5Hz)
- GNSS (GPS, 5Hz)
- IMU (50Hz)

## 车辆模型

Ackermann 四轮转向车辆，轴距 1.5m，轮距 0.8m

## 编译

```bash
cd /home/liuhao/workspace/drive
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## 运行

### 阶段一：建图

```bash
# 终端1: 启动仿真和建图节点 (gzserver无GUI)
ros2 launch drive_gazebo mapping.launch.py

# 终端2: 打开Gazebo可视化 (可选)
gzclient

# 终端3: 遥控驾驶
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 终端4: 可视化 (可选)
rviz2 -d $(ros2 pkg prefix drive_gazebo)/share/drive_gazebo/config/drive.rviz

# 建图完成后保存地图 (生成 .pcd + .pgm + .yaml)
ros2 service call /mapping/save_map drive_msgs/srv/SaveMap "{map_path: '$HOME/park_map'}"
```

### 阶段二：导航

```bash
# 终端1: 启动仿真和导航全栈 (使用PCD点云地图)
ros2 launch drive_gazebo navigation.launch.py map_file:=$HOME/park_map.pcd

# 终端2: 打开Gazebo可视化 (可选)
gzclient

# 终端3: RViz可视化 + 发送目标点
rviz2 -d $(ros2 pkg prefix drive_gazebo)/share/drive_gazebo/config/drive.rviz
# 在RViz中使用 "2D Goal Pose" 工具点击目标位置
```

## 话题列表

| 话题 | 类型 | 说明 |
|------|------|------|
| /velodyne_points | PointCloud2 | 原始3D点云 |
| /gps/fix | NavSatFix | GNSS数据 |
| /imu/data | Imu | IMU数据 |
| /odom | Odometry | 轮式里程计 |
| /sensing/no_ground_points | PointCloud2 | 去除地面后的点云 |
| /sensing/ground_points | PointCloud2 | 地面点云 |
| /perception/detected_objects | DetectedObjectArray | 检测到的障碍物 |
| /localization/vehicle_pose | PoseStamped | 车辆当前位姿 |
| /map | OccupancyGrid | 占据栅格地图(用于规划) |
| /map/pointcloud | PointCloud2 | PCD点云地图(用于ICP定位) |
| /planning/global_path | WaypointArray | 全局路径 |
| /planning/local_trajectory | WaypointArray | 局部轨迹 |
| /cmd_vel | Twist | 速度控制指令 |
