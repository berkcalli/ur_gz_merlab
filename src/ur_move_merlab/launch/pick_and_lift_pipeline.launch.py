from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    get_object_pose_delay = LaunchConfiguration("get_object_pose_delay")
    ur_move_interface_delay = LaunchConfiguration("ur_move_interface_delay")
    pick_and_lift_delay = LaunchConfiguration("pick_and_lift_delay")
    grasp_approach_offset_z = LaunchConfiguration("grasp_approach_offset_z")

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

    get_object_pose = TimerAction(
        period=get_object_pose_delay,
        actions=[
            Node(
                package="ur_move_merlab",
                executable="get_object_pose",
                output="screen",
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

    pick_and_lift_test = TimerAction(
        period=pick_and_lift_delay,
        actions=[
            Node(
                package="ur_move_merlab",
                executable="pick_and_lift_test",
                output="screen",
                parameters=[
                    {
                        "grasp_approach_offset_z": grasp_approach_offset_z,
                    }
                ],
            )
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "get_object_pose_delay",
                default_value="8.0",
                description="Seconds to wait before opening the camera click node.",
            ),
            DeclareLaunchArgument(
                "ur_move_interface_delay",
                default_value="12.0",
                description="Seconds to wait before starting the motion service interface.",
            ),
            DeclareLaunchArgument(
                "pick_and_lift_delay",
                default_value="25.0",
                description="Seconds to wait before starting pick_and_lift_test.",
            ),
            DeclareLaunchArgument(
                "grasp_approach_offset_z",
                default_value="0.2",
                description="Z offset added to the clicked point before grasping.",
            ),
            sim_launch,
            get_object_pose,
            ur_move_simple_interface,
            pick_and_lift_test,
        ]
    )
