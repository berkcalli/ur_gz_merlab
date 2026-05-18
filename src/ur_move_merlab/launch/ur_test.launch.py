from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ip = LaunchConfiguration("robot_ip")
    ur_type = LaunchConfiguration("ur_type")
    headless_mode = LaunchConfiguration("headless_mode")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    controller_spawner_timeout = LaunchConfiguration("controller_spawner_timeout")

    controllers_file = PathJoinSubstitution(
        [
            FindPackageShare("ur_move_merlab"),
            "config",
            "ur_test_controllers.yaml",
        ]
    )

    description_file = PathJoinSubstitution(
        [FindPackageShare("ur_robot_driver"), "urdf", "ur.urdf.xacro"]
    )
    input_recipe_filename = PathJoinSubstitution(
        [FindPackageShare("ur_robot_driver"), "resources", "rtde_input_recipe.txt"]
    )
    output_recipe_filename = PathJoinSubstitution(
        [FindPackageShare("ur_robot_driver"), "resources", "rtde_output_recipe.txt"]
    )

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            description_file,
            " ",
            "robot_ip:=",
            robot_ip,
            " ",
            "joint_limit_params:=",
            PathJoinSubstitution(
                [FindPackageShare("ur_description"), "config", ur_type, "joint_limits.yaml"]
            ),
            " ",
            "kinematics_params:=",
            PathJoinSubstitution(
                [FindPackageShare("ur_description"), "config", ur_type, "default_kinematics.yaml"]
            ),
            " ",
            "physical_params:=",
            PathJoinSubstitution(
                [FindPackageShare("ur_description"), "config", ur_type, "physical_parameters.yaml"]
            ),
            " ",
            "visual_params:=",
            PathJoinSubstitution(
                [FindPackageShare("ur_description"), "config", ur_type, "visual_parameters.yaml"]
            ),
            " ",
            "safety_limits:=true",
            " ",
            "safety_pos_margin:=0.15",
            " ",
            "safety_k_position:=20",
            " ",
            "name:=",
            ur_type,
            " ",
            "script_filename:=",
            PathJoinSubstitution(
                [FindPackageShare("ur_client_library"), "resources", "external_control.urscript"]
            ),
            " ",
            "input_recipe_filename:=",
            input_recipe_filename,
            " ",
            "output_recipe_filename:=",
            output_recipe_filename,
            " ",
            "tf_prefix:=",
            "",
            " ",
            "use_mock_hardware:=",
            use_mock_hardware,
            " ",
            "mock_sensor_commands:=false",
            " ",
            "headless_mode:=",
            headless_mode,
            " ",
            "use_tool_communication:=false",
            " ",
            "tool_parity:=0",
            " ",
            "tool_baud_rate:=115200",
            " ",
            "tool_stop_bits:=1",
            " ",
            "tool_rx_idle_chars:=1.5",
            " ",
            "tool_tx_idle_chars:=3.5",
            " ",
            "tool_device_name:=/tmp/ttyUR",
            " ",
            "tool_tcp_port:=54321",
            " ",
            "tool_voltage:=0",
            " ",
            "reverse_ip:=0.0.0.0",
            " ",
            "script_command_port:=50004",
            " ",
            "reverse_port:=50001",
            " ",
            "script_sender_port:=50002",
            " ",
            "trajectory_port:=50003",
        ]
    )

    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            ParameterFile(controllers_file, allow_substs=True),
            robot_description,
        ],
        output="screen",
    )

    dashboard_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_robot_driver"), "launch", "ur_dashboard_client.launch.py"]
            )
        ),
        launch_arguments={"robot_ip": robot_ip}.items(),
        condition=UnlessCondition(use_mock_hardware),
    )

    robot_state_helper = Node(
        package="ur_robot_driver",
        executable="robot_state_helper",
        name="ur_robot_state_helper",
        output="screen",
        parameters=[
            {"headless_mode": headless_mode},
            {"robot_ip": robot_ip},
        ],
        condition=UnlessCondition(use_mock_hardware),
    )

    urscript_interface = Node(
        package="ur_robot_driver",
        executable="urscript_interface",
        output="screen",
        parameters=[{"robot_ip": robot_ip}],
        condition=UnlessCondition(use_mock_hardware),
    )

    rsp = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_robot_driver"), "launch", "ur_rsp.launch.py"]
            )
        ),
        launch_arguments={
            "robot_ip": robot_ip,
            "ur_type": ur_type,
            "headless_mode": headless_mode,
            "use_mock_hardware": use_mock_hardware,
        }.items(),
    )

    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            controller_spawner_timeout,
            "joint_state_broadcaster",
            "joint_trajectory_controller",
        ],
        output="screen",
    )

    ur_test = Node(
        package="ur_move_merlab",
        executable="ur_test_node",
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_ip",
                default_value="192.168.1.2",
                description="UR robot IP address.",
            ),
            DeclareLaunchArgument(
                "ur_type",
                default_value="ur5",
                description="UR robot type (ur3, ur3e, ur5, ur5e, ur10, ur10e, ur16e).",
            ),
            DeclareLaunchArgument(
                "headless_mode",
                default_value="true",
                description="Enable headless mode for UR robot control.",
            ),
            DeclareLaunchArgument(
                "use_mock_hardware",
                default_value="false",
                description="Use mock hardware instead of a real UR robot.",
            ),
            DeclareLaunchArgument(
                "controller_spawner_timeout",
                default_value="60.0",
                description="Timeout for controller spawner startup.",
            ),
            dashboard_client,
            robot_state_helper,
            urscript_interface,
            rsp,
            control_node,
            controller_spawner,
            ur_test,
        ]
    )
