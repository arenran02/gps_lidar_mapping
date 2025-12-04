from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    map_frame = LaunchConfiguration("map_frame")
    base_frame = LaunchConfiguration("base_frame")
    lidar_frame = LaunchConfiguration("lidar_frame_id")
    imu_frame = LaunchConfiguration("imu_frame_id")
    gps_frame = LaunchConfiguration("gps_frame_id")
    lidar_topic = LaunchConfiguration("lidar_topic")
    gps_topic = LaunchConfiguration("gps_topic")
    imu_topic = LaunchConfiguration("imu_topic")
    voxel_leaf_size = LaunchConfiguration("voxel_leaf_size")
    downsample_interval = LaunchConfiguration("downsample_interval")
    output_filename = LaunchConfiguration("output_filename")

    static_tf_lidar = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_base_to_lidar",
        arguments=[
            "1.0",
            "0.0",
            "1.5",
            "0.0",
            "0.0",
            "0.0",
            base_frame,
            lidar_frame,
        ],
    )

    static_tf_imu = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_base_to_imu",
        arguments=[
            "0.0",
            "0.0",
            "1.2",
            "0.0",
            "0.0",
            "0.0",
            base_frame,
            imu_frame,
        ],
    )

    static_tf_gps = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_base_to_gps",
        arguments=[
            "0.0",
            "0.0",
            "1.8",
            "0.0",
            "0.0",
            "0.0",
            base_frame,
            gps_frame,
        ],
    )

    gps_imu_broadcaster = Node(
        package="bridge_mapping",
        executable="gps_imu_pose_broadcaster",
        name="gps_imu_pose_broadcaster",
        parameters=[
            {
                "map_frame": map_frame,
                "base_frame": base_frame,
                "gps_topic": gps_topic,
                "imu_topic": imu_topic,
            }
        ],
    )

    bridge_mapper = Node(
        package="bridge_mapping",
        executable="bridge_mapper",
        name="bridge_mapper",
        parameters=[
            {
                "lidar_topic": lidar_topic,
                "map_frame": map_frame,
                "lidar_frame": lidar_frame,
                "voxel_leaf_size": ParameterValue(voxel_leaf_size, value_type=float),
                "downsample_interval": ParameterValue(
                    downsample_interval, value_type=int
                ),
                "output_filename": output_filename,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("map_frame", default_value="map"),
            DeclareLaunchArgument("base_frame", default_value="base_link"),
            DeclareLaunchArgument("lidar_frame_id", default_value="hesai_lidar"),
            DeclareLaunchArgument("imu_frame_id", default_value="imu_link"),
            DeclareLaunchArgument("gps_frame_id", default_value="gps"),
            DeclareLaunchArgument("lidar_topic", default_value="/lidar_points"),
            DeclareLaunchArgument("gps_topic", default_value="/fix"),
            DeclareLaunchArgument("imu_topic", default_value="/imu/data"),
            DeclareLaunchArgument("voxel_leaf_size", default_value="0.1"),
            DeclareLaunchArgument("downsample_interval", default_value="50"),
            DeclareLaunchArgument("output_filename", default_value="bridge_map.pcd"),
            static_tf_lidar,
            static_tf_imu,
            static_tf_gps,
            gps_imu_broadcaster,
            bridge_mapper,
        ]
    )
