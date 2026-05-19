from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    execute_motion = LaunchConfiguration("execute_motion")
    use_gripper = LaunchConfiguration("use_gripper")
    camera_offset_xyzrpy = LaunchConfiguration("camera_offset_xyzrpy")
    grasp_offset_z = LaunchConfiguration("grasp_offset_z")
    pc_max_objects = LaunchConfiguration("pc_max_objects")
    pc_plane_distance_threshold = LaunchConfiguration("pc_plane_distance_threshold")
    pc_gripper_closing_axis = LaunchConfiguration("pc_gripper_closing_axis")
    pc_table_min_x = LaunchConfiguration("pc_table_min_x")
    pc_table_max_x = LaunchConfiguration("pc_table_max_x")
    pc_table_min_y = LaunchConfiguration("pc_table_min_y")
    pc_table_max_y = LaunchConfiguration("pc_table_max_y")
    pc_display_grasp = LaunchConfiguration("pc_display_grasp")
    pc_display_plane_debug = LaunchConfiguration("pc_display_plane_debug")
    pc_publish_grasp_markers = LaunchConfiguration("pc_publish_grasp_markers")
    pc_grasp_marker_topic = LaunchConfiguration("pc_grasp_marker_topic")
    pc_publish_camera_tf_for_rviz = LaunchConfiguration("pc_publish_camera_tf_for_rviz")
    pc_camera_tf_child_frame = LaunchConfiguration("pc_camera_tf_child_frame")
    pc_minimize_symmetric_grasp_rotation = LaunchConfiguration(
        "pc_minimize_symmetric_grasp_rotation"
    )

    real_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_move_merlab"),
                    "launch",
                    "real_click_pick_place.launch.py",
                ]
            )
        ),
        launch_arguments={
            "execute_motion": execute_motion,
            "use_gripper": use_gripper,
            "camera_offset_xyzrpy": camera_offset_xyzrpy,
            "grasp_offset_z": grasp_offset_z,
            "launch_real_click_pick_place": "false",
            "launch_get_object_pose": "false",
            "launch_real_pc_pick_place": "true",
            "initial_pose_xyzrpy": "[-0.257, -0.451, 0.158, -0.7, 0.71, 0.0, 0.0]",
            "pc_max_objects": pc_max_objects,
            "pc_plane_distance_threshold": pc_plane_distance_threshold,
            "pc_gripper_closing_axis": pc_gripper_closing_axis,
            "pc_table_min_x": pc_table_min_x,
            "pc_table_max_x": pc_table_max_x,
            "pc_table_min_y": pc_table_min_y,
            "pc_table_max_y": pc_table_max_y,
            "pc_display_grasp": pc_display_grasp,
            "pc_display_plane_debug": pc_display_plane_debug,
            "pc_publish_grasp_markers": pc_publish_grasp_markers,
            "pc_grasp_marker_topic": pc_grasp_marker_topic,
            "pc_publish_camera_tf_for_rviz": pc_publish_camera_tf_for_rviz,
            "pc_camera_tf_child_frame": pc_camera_tf_child_frame,
            "pc_minimize_symmetric_grasp_rotation": pc_minimize_symmetric_grasp_rotation,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "execute_motion",
                default_value="false",
                description="Set true to allow real robot motion.",
            ),
            DeclareLaunchArgument(
                "use_gripper",
                default_value="true",
                description="Use the Robotiq gripper during point-cloud pick-place.",
            ),
            DeclareLaunchArgument(
                "camera_offset_xyzrpy",
                default_value="[0.08, -0.065, 0.0, 0.0, 0.0, 1.57079632679]",
                description="Point-cloud pick-place camera pose relative to tool0 as [x, y, z, roll, pitch, yaw].",
            ),
            DeclareLaunchArgument(
                "grasp_offset_z",
                default_value="0.15",
                description="Point-cloud pick-place Z offset added to the detected grasp point for final TCP pose.",
            ),
            DeclareLaunchArgument(
                "pc_max_objects",
                default_value="0",
                description="Maximum point-cloud pick-place cycles. Use 0 to continue until no graspable objects remain.",
            ),
            DeclareLaunchArgument(
                "pc_plane_distance_threshold",
                default_value="0.012",
                description="RANSAC inlier distance threshold for the fitted table plane.",
            ),
            DeclareLaunchArgument(
                "pc_gripper_closing_axis",
                default_value="+y",
                description="Tool axis that closes across the detected short object axis: x, +y, -x, or -y.",
            ),
            DeclareLaunchArgument(
                "pc_table_min_x",
                default_value="-1.20",
                description="Point-cloud workspace minimum x in robot base frame.",
            ),
            DeclareLaunchArgument(
                "pc_table_max_x",
                default_value="0.60",
                description="Point-cloud workspace maximum x in robot base frame.",
            ),
            DeclareLaunchArgument(
                "pc_table_min_y",
                default_value="-0.80",
                description="Point-cloud workspace minimum y in robot base frame.",
            ),
            DeclareLaunchArgument(
                "pc_table_max_y",
                default_value="0.80",
                description="Point-cloud workspace maximum y in robot base frame.",
            ),
            DeclareLaunchArgument(
                "pc_display_grasp",
                default_value="true",
                description="Show the selected grasp as an OpenCV image overlay.",
            ),
            DeclareLaunchArgument(
                "pc_display_plane_debug",
                default_value="true",
                description="Show the fitted table plane and height-filtered object points as an OpenCV image overlay.",
            ),
            DeclareLaunchArgument(
                "pc_publish_grasp_markers",
                default_value="true",
                description="Publish selected point-cloud grasp markers for RViz.",
            ),
            DeclareLaunchArgument(
                "pc_grasp_marker_topic",
                default_value="/real_pc_pick_place/grasp_markers",
                description="MarkerArray topic for selected point-cloud grasp visualization.",
            ),
            DeclareLaunchArgument(
                "pc_publish_camera_tf_for_rviz",
                default_value="true",
                description="Publish a dynamic camera point-cloud TF for RViz using the live TCP pose and camera_offset_xyzrpy.",
            ),
            DeclareLaunchArgument(
                "pc_camera_tf_child_frame",
                default_value="camera_depth_optical_frame",
                description="Child frame for the RViz camera TF; latest point-cloud frame_id overrides this when available.",
            ),
            DeclareLaunchArgument(
                "pc_minimize_symmetric_grasp_rotation",
                default_value="true",
                description="Choose the 180-degree equivalent grasp orientation that is closest to the current TCP orientation.",
            ),
            real_stack,
        ]
    )
