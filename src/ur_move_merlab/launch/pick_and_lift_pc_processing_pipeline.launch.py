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
    pre_grasp_hover_offset_z = LaunchConfiguration("pre_grasp_hover_offset_z")
    min_grasp_table_clearance = LaunchConfiguration("min_grasp_table_clearance")
    lift_height = LaunchConfiguration("lift_height")
    gripper_closed_position = LaunchConfiguration("gripper_closed_position")
    gripper_close_wait_sec = LaunchConfiguration("gripper_close_wait_sec")
    display_grasp = LaunchConfiguration("display_grasp")
    display_grasp_wait_sec = LaunchConfiguration("display_grasp_wait_sec")
    place_x = LaunchConfiguration("place_x")
    place_y = LaunchConfiguration("place_y")
    place_z = LaunchConfiguration("place_z")
    place_transfer_z = LaunchConfiguration("place_transfer_z")
    max_objects = LaunchConfiguration("max_objects")
    table_min_x = LaunchConfiguration("table_min_x")
    table_max_x = LaunchConfiguration("table_max_x")
    table_min_y = LaunchConfiguration("table_min_y")
    table_max_y = LaunchConfiguration("table_max_y")
    voxel_leaf_size = LaunchConfiguration("voxel_leaf_size")
    plane_distance_threshold = LaunchConfiguration("plane_distance_threshold")
    object_min_height = LaunchConfiguration("object_min_height")
    object_max_height = LaunchConfiguration("object_max_height")
    cluster_tolerance = LaunchConfiguration("cluster_tolerance")
    top_surface_thickness = LaunchConfiguration("top_surface_thickness")
    release_base_joint_delta_deg = LaunchConfiguration("release_base_joint_delta_deg")
    release_joint_move_time_sec = LaunchConfiguration("release_joint_move_time_sec")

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
                        "pre_grasp_hover_offset_z": pre_grasp_hover_offset_z,
                        "min_grasp_table_clearance": min_grasp_table_clearance,
                        "lift_height": lift_height,
                        "gripper_closed_position": gripper_closed_position,
                        "gripper_close_wait_sec": gripper_close_wait_sec,
                        "display_grasp": display_grasp,
                        "display_grasp_wait_sec": display_grasp_wait_sec,
                        "place_x": place_x,
                        "place_y": place_y,
                        "place_z": place_z,
                        "place_transfer_z": place_transfer_z,
                        "max_objects": max_objects,
                        "table_min_x": table_min_x,
                        "table_max_x": table_max_x,
                        "table_min_y": table_min_y,
                        "table_max_y": table_max_y,
                        "voxel_leaf_size": voxel_leaf_size,
                        "plane_distance_threshold": plane_distance_threshold,
                        "object_min_height": object_min_height,
                        "object_max_height": object_max_height,
                        "cluster_tolerance": cluster_tolerance,
                        "top_surface_thickness": top_surface_thickness,
                        "release_base_joint_delta_deg": release_base_joint_delta_deg,
                        "release_joint_move_time_sec": release_joint_move_time_sec,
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
                default_value="0.17",
                description="Z offset added to the detected grasp pose before grasping.",
            ),
            DeclareLaunchArgument(
                "pre_grasp_hover_offset_z",
                default_value="0.15",
                description="Additional Z offset used for the hover waypoint above the grasp pose.",
            ),
            DeclareLaunchArgument(
                "min_grasp_table_clearance",
                default_value="0.05",
                description="Minimum grasp target Z clearance above the detected table plane.",
            ),
            DeclareLaunchArgument(
                "lift_height",
                default_value="0.15",
                description="Z lift distance after closing the gripper.",
            ),
            DeclareLaunchArgument(
                "gripper_closed_position",
                default_value="0.700",
                description="Robotiq finger joint target used while grasping.",
            ),
            DeclareLaunchArgument(
                "gripper_close_wait_sec",
                default_value="2.5",
                description="Seconds to hold the close command before lifting.",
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
                "place_x",
                default_value="0.45",
                description="Target x position for releasing objects outside the table.",
            ),
            DeclareLaunchArgument(
                "place_y",
                default_value="-0.38",
                description="Target y position for releasing objects outside the table.",
            ),
            DeclareLaunchArgument(
                "place_z",
                default_value="0.85",
                description="Target z position for releasing objects outside the table.",
            ),
            DeclareLaunchArgument(
                "place_transfer_z",
                default_value="1.05",
                description="High-clearance z position used while carrying objects outside the table.",
            ),
            DeclareLaunchArgument(
                "max_objects",
                default_value="10",
                description="Maximum pick-place cycles before stopping.",
            ),
            DeclareLaunchArgument(
                "table_min_x",
                default_value="0.15",
                description="Minimum x bound for objects considered to be on the table.",
            ),
            DeclareLaunchArgument(
                "table_max_x",
                default_value="0.75",
                description="Maximum x bound for objects considered to be on the table.",
            ),
            DeclareLaunchArgument(
                "table_min_y",
                default_value="-0.35",
                description="Minimum y bound for objects considered to be on the table.",
            ),
            DeclareLaunchArgument(
                "table_max_y",
                default_value="0.35",
                description="Maximum y bound for objects considered to be on the table.",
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
            DeclareLaunchArgument(
                "release_base_joint_delta_deg",
                default_value="90.0",
                description="Degrees added to shoulder_pan_joint after lifting for release.",
            ),
            DeclareLaunchArgument(
                "release_joint_move_time_sec",
                default_value="0.5",
                description="Time from start for the release joint trajectory point.",
            ),
            sim_launch,
            ur_move_simple_interface,
            pick_and_lift_pc_processing,
        ]
    )
