# gps_lidar_mapping

A ROS 2 Humble package that publishes the `map → base_link` transform from GPS (RTK) + IMU and accumulates LiDAR points in the `map` frame to generate a bridge section PCD map.

## Nodes

| Node | Description |
| --- | --- |
| `gps_imu_pose_broadcaster` | Subscribes to `/fix` and `/imu/data`, latches the first GPS fix as ENU origin, and continuously broadcasts `map→base_link` TF using ENU offsets + IMU orientation. |
| `bridge_mapper` | Subscribes to `/lidar_points`, transforms them into the map frame, accumulates the cloud with periodic VoxelGrid filtering, and saves a binary PCD when shutting down. |
| Static TF publishers | Three `static_transform_publisher` instances for `base_link → hesai_lidar`, `base_link → imu_link`, and `base_link → gps`. |

## Dependencies

- ROS 2 Humble (rclcpp, tf2, tf2_ros, tf2_sensor_msgs, sensor_msgs, geometry_msgs)
- PCL (filters, io) and `pcl_conversions`

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select bridge_mapping
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
# When using per-package install prefixes:
source ~/ros2_ws/install/bridge_mapping/share/bridge_mapping/local_setup.bash
```

## Launch

```bash
ros2 launch bridge_mapping bridge_mapping.launch.py \
  map_frame:=map base_frame:=base_link \
  lidar_frame_id:=hesai_lidar imu_frame_id:=imu_link gps_frame_id:=gps \
  lidar_topic:=/lidar_points gps_topic:=/fix imu_topic:=/imu/data \
  voxel_leaf_size:=0.15 downsample_interval:=30 \
  output_filename:=bridge_map_20250116.pcd
```

### Launch arguments & parameters

| Name | Default | Description |
| --- | --- | --- |
| `map_frame`, `base_frame` | `map`, `base_link` | Root / child frames for TF tree |
| `lidar_frame_id`, `imu_frame_id`, `gps_frame_id` | `hesai_lidar`, `imu_link`, `gps` | Frames used by static TF publishers |
| `lidar_topic`, `gps_topic`, `imu_topic` | `/lidar_points`, `/fix`, `/imu/data` | Sensor topics |
| `voxel_leaf_size` | `0.1` | VoxelGrid leaf size (meters) in `bridge_mapper` |
| `downsample_interval` | `50` | Downsample frequency in frames |
| `output_filename` | `bridge_map.pcd` | PCD file written on shutdown |

Adjust the static TF translations/rotations inside the launch file to match your vehicle’s sensor baselines.

## Typical workflow

```bash
# Terminal 1: start mapping pipeline
ros2 launch bridge_mapping bridge_mapping.launch.py

# Terminal 2: play rosbag with required topics
ros2 bag play your_bridge_run.bag --clock
```

Press Ctrl+C to stop the nodes; the accumulated map is saved as `output_filename` in the current working directory. Visualize the result with CloudCompare, Meshlab, or RViz2 (PointCloud/PointCloud2).
