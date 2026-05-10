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
    simple_grasping_delay = LaunchConfiguration("simple_grasping_delay")
    ur_move_interface_delay = LaunchConfiguration("ur_move_interface_delay")
    pick_and_lift_delay = LaunchConfiguration("pick_and_lift_delay")
    grasp_approach_offset_z = LaunchConfiguration("grasp_approach_offset_z")
    lift_height = LaunchConfiguration("lift_height")
    use_detected_grasp_orientation = LaunchConfiguration("use_detected_grasp_orientation")
    display_grasp = LaunchConfiguration("display_grasp")
    display_grasp_wait_sec = LaunchConfiguration("display_grasp_wait_sec")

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

    simple_grasping = TimerAction(
        period=simple_grasping_delay,
        actions=[
            Node(
                package="simple_grasping",
                executable="basic_grasping_perception_node",
                output="screen",
                parameters=[
                    {
                        "frame_id": "base_link",
                        "debug_topics": True,
                    }
                ],
                remappings=[
                    ("/head_camera/depth_registered/points", "/camera/points"),
                ],
            )
        ],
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

    pick_and_lift_simple_grasping = TimerAction(
        period=pick_and_lift_delay,
        actions=[
            Node(
                package="ur_move_merlab",
                executable="pick_and_lift_simple_grasping",
                output="screen",
                parameters=[
                    {
                        "find_objects_action": "find_objects",
                        "grasp_approach_offset_z": grasp_approach_offset_z,
                        "lift_height": lift_height,
                        "use_detected_grasp_orientation": use_detected_grasp_orientation,
                        "display_grasp": display_grasp,
                        "display_grasp_wait_sec": display_grasp_wait_sec,
                    }
                ],
            )
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "simple_grasping_delay",
                default_value="12.0",
                description="Seconds to wait before starting simple_grasping perception.",
            ),
            DeclareLaunchArgument(
                "ur_move_interface_delay",
                default_value="16.0",
                description="Seconds to wait before starting the motion service interface.",
            ),
            DeclareLaunchArgument(
                "pick_and_lift_delay",
                default_value="28.0",
                description="Seconds to wait before starting pick_and_lift_simple_grasping.",
            ),
            DeclareLaunchArgument(
                "grasp_approach_offset_z",
                default_value="0.05",
                description="Z offset added to the detected grasp pose before grasping.",
            ),
            DeclareLaunchArgument(
                "lift_height",
                default_value="0.15",
                description="Z lift distance after closing the gripper.",
            ),
            DeclareLaunchArgument(
                "use_detected_grasp_orientation",
                default_value="true",
                description="Use simple_grasping's grasp orientation instead of fixed top-down.",
            ),
            DeclareLaunchArgument(
                "display_grasp",
                default_value="true",
                description="Display the selected grasp in an OpenCV window.",
            ),
            DeclareLaunchArgument(
                "display_grasp_wait_sec",
                default_value="3.0",
                description="Seconds to show the OpenCV grasp display before moving.",
            ),
            sim_launch,
            simple_grasping,
            ur_move_simple_interface,
            pick_and_lift_simple_grasping,
        ]
    )
