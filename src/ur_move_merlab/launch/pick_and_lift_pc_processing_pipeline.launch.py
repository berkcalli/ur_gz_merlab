from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ur_move_interface_delay = LaunchConfiguration("ur_move_interface_delay")
    pick_and_lift_delay = LaunchConfiguration("pick_and_lift_delay")
    point_cloud_topic = LaunchConfiguration("point_cloud_topic")
    image_topic = LaunchConfiguration("image_topic")
    grasp_approach_offset_z = LaunchConfiguration("grasp_approach_offset_z")
    lift_height = LaunchConfiguration("lift_height")
    display_grasp = LaunchConfiguration("display_grasp")
    display_grasp_wait_sec = LaunchConfiguration("display_grasp_wait_sec")
    voxel_leaf_size = LaunchConfiguration("voxel_leaf_size")
    plane_distance_threshold = LaunchConfiguration("plane_distance_threshold")
    object_min_height = LaunchConfiguration("object_min_height")
    object_max_height = LaunchConfiguration("object_max_height")
    cluster_tolerance = LaunchConfiguration("cluster_tolerance")
    top_surface_thickness = LaunchConfiguration("top_surface_thickness")

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_simulation_gz"),
                    "launch",
                    "ur_sim_moveit_w_gripper_env.launch.py",
                ]
            )
        )
    )

    ur_move_simple_interface = TimerAction(
        period=ur_move_interface_delay,
        actions=[
            Node(
                package="ur_move_merlab",
                executable="ur_move_simple_interface",
                output="screen",
            )
        ],
    )

    pick_and_lift_pc_processing = TimerAction(
        period=pick_and_lift_delay,
        actions=[
            Node(
                package="ur_move_merlab",
                executable="pick_and_lift_pc_processing",
                output="screen",
                parameters=[
                    {
                        "point_cloud_topic": point_cloud_topic,
                        "image_topic": image_topic,
                        "grasp_approach_offset_z": grasp_approach_offset_z,
                        "lift_height": lift_height,
                        "display_grasp": display_grasp,
                        "display_grasp_wait_sec": display_grasp_wait_sec,
                        "voxel_leaf_size": voxel_leaf_size,
                        "plane_distance_threshold": plane_distance_threshold,
                        "object_min_height": object_min_height,
                        "object_max_height": object_max_height,
                        "cluster_tolerance": cluster_tolerance,
                        "top_surface_thickness": top_surface_thickness,
                    }
                ],
            )
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "ur_move_interface_delay",
                default_value="16.0",
                description="Seconds to wait before starting the motion service interface.",
            ),
            DeclareLaunchArgument(
                "pick_and_lift_delay",
                default_value="28.0",
                description="Seconds to wait before starting point-cloud pick and lift.",
            ),
            DeclareLaunchArgument(
                "point_cloud_topic",
                default_value="/camera/points",
                description="PointCloud2 topic used for plane and object segmentation.",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/camera/image",
                description="Camera image topic used to draw the detected grasp rectangle.",
            ),
            DeclareLaunchArgument(
                "grasp_approach_offset_z",
                default_value="0.2",
                description="Z offset added to the detected grasp pose before grasping.",
            ),
            DeclareLaunchArgument(
                "lift_height",
                default_value="0.15",
                description="Z lift distance after closing the gripper.",
            ),
            DeclareLaunchArgument(
                "display_grasp",
                default_value="true",
                description="Show the detected grasp rectangle in an OpenCV image window.",
            ),
            DeclareLaunchArgument(
                "display_grasp_wait_sec",
                default_value="3.0",
                description="Seconds to show the detected grasp image before moving.",
            ),
            DeclareLaunchArgument(
                "voxel_leaf_size",
                default_value="0.006",
                description="Voxel downsample leaf size in meters.",
            ),
            DeclareLaunchArgument(
                "plane_distance_threshold",
                default_value="0.012",
                description="RANSAC inlier distance threshold for the support plane.",
            ),
            DeclareLaunchArgument(
                "object_min_height",
                default_value="0.025",
                description="Minimum object height above the support plane.",
            ),
            DeclareLaunchArgument(
                "object_max_height",
                default_value="0.35",
                description="Maximum object height above the support plane.",
            ),
            DeclareLaunchArgument(
                "cluster_tolerance",
                default_value="0.045",
                description="XY Euclidean clustering tolerance in meters.",
            ),
            DeclareLaunchArgument(
                "top_surface_thickness",
                default_value="0.025",
                description="Thickness below each cluster top used for top-surface PCA.",
            ),
            sim_launch,
            ur_move_simple_interface,
            pick_and_lift_pc_processing,
        ]
    )
