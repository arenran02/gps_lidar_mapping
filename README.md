# bridge_mapping

GPS(RTK) + IMU 센서로 `map → base_link` TF를 퍼블리시하고, LiDAR 포인트를 `map` 프레임에 누적하여 교량(bridge) 구간 PCD 맵을 만드는 ROS 2 Humble 패키지입니다.

## 구성

| 노드 | 설명 |
| --- | --- |
| `gps_imu_pose_broadcaster` | `/fix` + `/imu/data`를 받아 ENU 기준 `map→base_link` TF를 지속적으로 브로드캐스트 |
| `bridge_mapper` | `/lidar_points`를 `map` 프레임으로 변환해 누적, 주기적으로 VoxelGrid 적용 후 종료 시 `bridge_map.pcd` 저장 |
| Static TF 3개 | `base_link → hesai_lidar`, `base_link → imu_link`, `base_link → gps` (launch 파일에 기본 값 포함) |

## 의존성

- ROS 2 Humble (rclcpp, tf2, tf2_ros, tf2_sensor_msgs 등)
- sensor_msgs, geometry_msgs
- PCL (filters, io), pcl_conversions

## 빌드

```bash
cd ~/ros2_ws
colcon build --packages-select bridge_mapping
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
# 개별 install 구조를 사용 중이라면 아래도 실행
source ~/ros2_ws/install/bridge_mapping/share/bridge_mapping/local_setup.bash
```

## 실행

```bash
ros2 launch bridge_mapping bridge_mapping.launch.py \
  map_frame:=map base_frame:=base_link \
  lidar_frame_id:=hesai_lidar imu_frame_id:=imu_link gps_frame_id:=gps \
  lidar_topic:=/lidar_points gps_topic:=/fix imu_topic:=/imu/data \
  voxel_leaf_size:=0.15 downsample_interval:=30 \
  output_filename:=bridge_map_20250116.pcd
```

### 주요 파라미터 / Launch 인자

| 이름 | 기본값 | 설명 |
| --- | --- | --- |
| `map_frame`, `base_frame` | `map`, `base_link` | TF 트리 기준 프레임 |
| `lidar_frame_id`, `imu_frame_id`, `gps_frame_id` | `hesai_lidar`, `imu_link`, `gps` | static TF 부모/자식 프레임 |
| `lidar_topic`, `gps_topic`, `imu_topic` | `/lidar_points`, `/fix`, `/imu/data` | 센서 토픽 이름 |
| `voxel_leaf_size` | `0.1` | `bridge_mapper` VoxelGrid 크기 (m) |
| `downsample_interval` | `50` | 몇 프레임마다 다운샘플할지 |
| `output_filename` | `bridge_map.pcd` | 저장할 PCD 파일명 |

정적 TF의 변위/자세는 실제 센서 배치에 맞게 launch 파일을 수정해야 합니다.

## 워크플로 예시

```bash
# 터미널 1: 매핑 파이프라인 실행
ros2 launch bridge_mapping bridge_mapping.launch.py

# 터미널 2: rosbag 재생
ros2 bag play your_bridge_run.bag --clock
```

Ctrl+C 로 종료하면 현재 디렉토리에 `output_filename`으로 지정한 PCD가 저장됩니다. CloudCompare, Meshlab, RViz2 등으로 결과를 열어 확인합니다.
