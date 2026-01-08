# sqrtVINS ROS2 话题说明文档

## 输入话题 (Subscribed Topics)

| 话题名 | 消息类型 | 说明 |
|--------|----------|------|
| `/cam0/image_raw` | sensor_msgs/Image | 左相机原始图像 (752x480, mono8) |
| `/cam1/image_raw` | sensor_msgs/Image | 右相机原始图像 (752x480, mono8) |
| `/imu0` | sensor_msgs/Imu | IMU数据 (加速度计+陀螺仪, 200Hz) |

## 输出话题 (Published Topics)

### 位姿和轨迹

| 话题名 | 消息类型 | 说明 |
|--------|----------|------|
| `/ov_srvins/poseimu` | geometry_msgs/PoseWithCovarianceStamped | IMU位姿估计 (带协方差) |
| `/ov_srvins/odomimu` | nav_msgs/Odometry | IMU里程计 (位姿+速度) |
| `/ov_srvins/pathimu` | nav_msgs/Path | IMU轨迹路径 (用于RVIZ可视化) |
| `/ov_srvins/posegt` | geometry_msgs/PoseStamped | 真值位姿 (如果提供) |
| `/ov_srvins/pathgt` | nav_msgs/Path | 真值轨迹路径 |

### 特征点云

| 话题名 | 消息类型 | 说明 |
|--------|----------|------|
| `/ov_srvins/points_msckf` | sensor_msgs/PointCloud2 | MSCKF特征点云 (已三角化的临时特征) |
| `/ov_srvins/points_slam` | sensor_msgs/PointCloud2 | SLAM特征点云 (状态向量中的持久特征) |
| `/ov_srvins/points_aruco` | sensor_msgs/PointCloud2 | ArUco标记点云 (如果启用) |
| `/ov_srvins/points_sim` | sensor_msgs/PointCloud2 | 仿真特征点云 (仅仿真模式) |

### 可视化

| 话题名 | 消息类型 | 说明 |
|--------|----------|------|
| `/ov_srvins/trackhist` | sensor_msgs/Image | 特征跟踪历史图像 (显示特征点轨迹) |
| `/ov_srvins/loop_feats` | sensor_msgs/Image | 回环检测特征图像 (如果启用回环) |

### TF变换

| 话题名 | 消息类型 | 说明 |
|--------|----------|------|
| `/tf` | tf2_msgs/TFMessage | 动态坐标变换 (global -> imu) |
| `/tf_static` | tf2_msgs/TFMessage | 静态坐标变换 (imu -> cam0, imu -> cam1) |

## RVIZ交互话题

| 话题名 | 消息类型 | 说明 |
|--------|----------|------|
| `/clicked_point` | geometry_msgs/PointStamped | RVIZ中点击的点 |
| `/initialpose` | geometry_msgs/PoseWithCovarianceStamped | RVIZ中设置的初始位姿 |
| `/move_base_simple/goal` | geometry_msgs/PoseStamped | RVIZ中设置的目标点 |

## 系统话题

| 话题名 | 消息类型 | 说明 |
|--------|----------|------|
| `/parameter_events` | rcl_interfaces/ParameterEvent | ROS2参数变更事件 |
| `/rosout` | rcl_interfaces/Log | ROS2日志输出 |

---

## 坐标系说明

- **global**: 全局/世界坐标系 (重力对齐)
- **imu**: IMU坐标系 (机体坐标系)
- **cam0**: 左相机坐标系
- **cam1**: 右相机坐标系

## 常用命令

```bash
# 查看所有话题
ros2 topic list

# 查看话题频率
ros2 topic hz /ov_srvins/odomimu

# 查看话题内容
ros2 topic echo /ov_srvins/poseimu

# 录制数据
ros2 bag record /cam0/image_raw /cam1/image_raw /imu0 /ov_srvins/odomimu /ov_srvins/pathimu
```
