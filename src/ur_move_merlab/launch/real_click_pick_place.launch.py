from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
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
    joint_limit_params_file = LaunchConfiguration("joint_limit_params_file")
    headless_mode = LaunchConfiguration("headless_mode")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    reverse_ip = LaunchConfiguration("reverse_ip")
    controller_spawner_timeout = LaunchConfiguration("controller_spawner_timeout")
    launch_rviz = LaunchConfiguration("launch_rviz")
    warehouse_sqlite_path = LaunchConfiguration("warehouse_sqlite_path")
    launch_servo = LaunchConfiguration("launch_servo")
    use_sim_time = LaunchConfiguration("use_sim_time")
    publish_robot_description_semantic = LaunchConfiguration(
        "publish_robot_description_semantic"
    )
    execute_motion = LaunchConfiguration("execute_motion")
    point_cloud_topic = LaunchConfiguration("point_cloud_topic")
    image_topic = LaunchConfiguration("image_topic")
    sample_point_topic = LaunchConfiguration("sample_point_topic")
    target_frame = LaunchConfiguration("target_frame")
    use_robot_pose_for_camera = LaunchConfiguration("use_robot_pose_for_camera")
    camera_offset_xyzrpy = LaunchConfiguration("camera_offset_xyzrpy")
    camera_points_are_optical_frame = LaunchConfiguration("camera_points_are_optical_frame")
    tcp_pose_topic = LaunchConfiguration("tcp_pose_topic")
    move_to_initial_pose_on_startup = LaunchConfiguration("move_to_initial_pose_on_startup")
    initial_pose_xyzrpy = LaunchConfiguration("initial_pose_xyzrpy")
    initial_pose_frame = LaunchConfiguration("initial_pose_frame")
    initial_pose_rotation_format = LaunchConfiguration("initial_pose_rotation_format")
    initial_pose_delay_sec = LaunchConfiguration("initial_pose_delay_sec")
    initial_pose_ready_timeout_sec = LaunchConfiguration("initial_pose_ready_timeout_sec")
    initial_pose_position_tolerance = LaunchConfiguration("initial_pose_position_tolerance")
    initial_pose_orientation_tolerance = LaunchConfiguration("initial_pose_orientation_tolerance")
    approach_offset_z = LaunchConfiguration("approach_offset_z")
    grasp_offset_z = LaunchConfiguration("grasp_offset_z")
    lift_distance_z = LaunchConfiguration("lift_distance_z")
    enforce_workspace_bounds = LaunchConfiguration("enforce_workspace_bounds")
    tcp_xyzrpy = LaunchConfiguration("tcp_xyzrpy")
    payload_mass = LaunchConfiguration("payload_mass")
    payload_cog = LaunchConfiguration("payload_cog")
    use_gripper = LaunchConfiguration("use_gripper")
    gripper_action_name = LaunchConfiguration("gripper_action_name")
    launch_realsense = LaunchConfiguration("launch_realsense")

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
            joint_limit_params_file,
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
            "reverse_ip:=",
            reverse_ip,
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
        respawn=True,
        respawn_delay=3.0,
    )

    dashboard_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_robot_driver"),
                    "launch",
                    "ur_dashboard_client.launch.py",
                ]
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
            "reverse_ip": reverse_ip,
            "joint_limit_params_file": joint_limit_params_file,
        }.items(),
    )

    ensure_ur_controllers = Node(
        package="ur_move_merlab",
        executable="ensure_ur_controllers",
        output="screen",
        parameters=[
            {
                "controllers": [
                    "joint_state_broadcaster",
                    "scaled_joint_trajectory_controller",
                    "tcp_pose_broadcaster",
                ],
                "controller_manager": "/controller_manager",
                "retry_period_sec": 2.0,
                "service_timeout_sec": 1.0,
            }
        ],
    )

    # MoveIt
    ur_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_moveit_config"),
                    "launch",
                    "ur_moveit.launch.py",
                ]
            )
        ),
        launch_arguments=[
            ("ur_type", ur_type),
            ("launch_rviz", launch_rviz),
            ("warehouse_sqlite_path", warehouse_sqlite_path),
            ("launch_servo", launch_servo),
            ("use_sim_time", use_sim_time),
            ("publish_robot_description_semantic", publish_robot_description_semantic),
        ],
    )

    # Note: Robotiq gripper controller needs to be launched separately if not included in UR driver
    # ros2 launch robotiq_controllers robotiq_controller.launch.py (if available)
    # or load the controller manually: ros2 control load_controller robotiq_gripper_controller

    realsense_camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("realsense2_camera"),
                    "launch",
                    "rs_launch.py",
                ]
            )
        ),
        launch_arguments=[
            ("camera_name", "camera"),
            ("camera_namespace", "camera"),
            ("depth_module.depth_profile", "640x480x30"),
            ("rgb_camera.color_profile", "640x480x30"),
            ("align_depth.enable", "true"),
            ("pointcloud.enable", "true"),
            ("pointcloud.stream_filter", "2"),
            ("pointcloud.allow_no_texture_points", "true"),
            ("pointcloud.ordered_pc", "true"),
            ("publish_tf", "false"),
        ],
        condition=IfCondition(launch_realsense),
    )

    get_object_pose = Node(
        package="ur_move_merlab",
        executable="get_object_pose",
        output="log",
        parameters=[
            {
                "point_cloud_topic": point_cloud_topic,
                "image_topic": image_topic,
                "sample_point_topic": sample_point_topic,
            }
        ],
    )

    real_click_pick_place = Node(
        package="ur_move_merlab",
        executable="real_click_pick_place",
        output="screen",
        parameters=[
            {
                "execute_motion": execute_motion,
                "sample_point_topic": sample_point_topic,
                "target_frame": target_frame,
                "use_robot_pose_for_camera": use_robot_pose_for_camera,
                "camera_offset_xyzrpy": camera_offset_xyzrpy,
                "camera_points_are_optical_frame": camera_points_are_optical_frame,
                "tcp_pose_topic": tcp_pose_topic,
                "move_to_initial_pose_on_startup": move_to_initial_pose_on_startup,
                "initial_pose_xyzrpy": initial_pose_xyzrpy,
                "initial_pose_frame": initial_pose_frame,
                "initial_pose_rotation_format": initial_pose_rotation_format,
                "initial_pose_delay_sec": initial_pose_delay_sec,
                "initial_pose_ready_timeout_sec": initial_pose_ready_timeout_sec,
                "initial_pose_position_tolerance": initial_pose_position_tolerance,
                "initial_pose_orientation_tolerance": initial_pose_orientation_tolerance,
                "approach_offset_z": approach_offset_z,
                "grasp_offset_z": grasp_offset_z,
                "lift_distance_z": lift_distance_z,
                "enforce_workspace_bounds": enforce_workspace_bounds,
                "tcp_xyzrpy": tcp_xyzrpy,
                "payload_mass": payload_mass,
                "payload_cog": payload_cog,
                "use_gripper": use_gripper,
                "gripper_action_name": gripper_action_name,
            }
        ],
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
                "joint_limit_params_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("ur_move_merlab"),
                        "config",
                        "ur5_joint_limits_wide.yaml",
                    ]
                ),
                description="Joint limits file used in the real robot description.",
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
                "reverse_ip",
                default_value="0.0.0.0",
                description="PC IP address reachable from the robot for reverse/script connections.",
            ),
            DeclareLaunchArgument(
                "controller_spawner_timeout",
                default_value="60.0",
                description="Timeout for controller spawner startup.",
            ),
            DeclareLaunchArgument(
                "warehouse_sqlite_path",
                default_value="/tmp/warehouse_ros.sqlite",
                description="Path where MoveIt should store the warehouse database.",
            ),
            DeclareLaunchArgument(
                "launch_rviz",
                default_value="false",
                description="Launch MoveIt RViz.",
            ),
            DeclareLaunchArgument(
                "launch_servo",
                default_value="false",
                description="Launch MoveIt Servo.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation time.",
            ),
            DeclareLaunchArgument(
                "publish_robot_description_semantic",
                default_value="true",
                description="MoveGroup publishes robot description semantic.",
            ),
            DeclareLaunchArgument(
                "execute_motion",
                default_value="true",
                description="Set true to allow real robot motion. False logs planned poses only.",
            ),
            DeclareLaunchArgument(
                "launch_realsense",
                default_value="true",
                description="Launch the RealSense camera node.",
            ),
            DeclareLaunchArgument(
                "point_cloud_topic",
                default_value="/camera/camera/depth/color/points",
                description="RealSense registered point cloud topic.",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/camera/camera/color/image_raw",
                description="RealSense color image topic used for clicking.",
            ),
            DeclareLaunchArgument(
                "sample_point_topic",
                default_value="/sample_point",
                description="Clicked 3D point topic published by get_object_pose.",
            ),
            DeclareLaunchArgument(
                "target_frame",
                default_value="base_link",
                description="Robot base frame used by the UR controller and camera TF.",
            ),
            DeclareLaunchArgument(
                "use_robot_pose_for_camera",
                default_value="true",
                description="Use current tool0 pose plus camera_offset_xyzrpy instead of TF camera calibration.",
            ),
            DeclareLaunchArgument(
                "camera_offset_xyzrpy",
                default_value="[0.12, 0.02, 0.0, 0.0, 0.0, 0.0]",
                description="Camera pose relative to tool0 as [x, y, z, roll, pitch, yaw]. Default is camera origin 8 cm along tool0 +X.",
            ),
            DeclareLaunchArgument(
                "camera_points_are_optical_frame",
                default_value="true",
                description="Convert RealSense optical XYZ points to tool-aligned camera body coordinates before applying tool0 pose.",
            ),
            DeclareLaunchArgument(
                "tcp_pose_topic",
                default_value="/tcp_pose_broadcaster/pose",
                description="PoseStamped topic from the UR tcp_pose_broadcaster.",
            ),
            DeclareLaunchArgument(
                "move_to_initial_pose_on_startup",
                default_value="true",
                description="Move the robot to initial_pose_xyzrpy after startup.",
            ),
            DeclareLaunchArgument(
                "initial_pose_xyzrpy",
                default_value="[-0.591, -0.011, 0.45, 0.0, 1.0, 0.0, 0.0]",
                description="Initial TCP pose as [x, y, z, qx, qy, qz, qw].",
            ),
            DeclareLaunchArgument(
                "initial_pose_frame",
                default_value="base",
                description="Frame for initial_pose_xyzrpy.",
            ),
            DeclareLaunchArgument(
                "initial_pose_rotation_format",
                default_value="xyzw",
                description="Rotation format for initial_pose_xyzrpy: xyzw, rotvec, or rpy.",
            ),
            DeclareLaunchArgument(
                "initial_pose_delay_sec",
                default_value="2.0",
                description="Delay before commanding the initial TCP pose.",
            ),
            DeclareLaunchArgument(
                "initial_pose_ready_timeout_sec",
                default_value="60.0",
                description="Time to wait for joint states and active controller before initial move.",
            ),
            DeclareLaunchArgument(
                "initial_pose_position_tolerance",
                default_value="0.005",
                description="Position tolerance in meters for the initial pose goal.",
            ),
            DeclareLaunchArgument(
                "initial_pose_orientation_tolerance",
                default_value="0.05",
                description="Orientation tolerance in radians for the initial pose goal.",
            ),
            DeclareLaunchArgument(
                "approach_offset_z",
                default_value="0.2",
                description="Hover distance above the clicked grasp point.",
            ),
            DeclareLaunchArgument(
                "grasp_offset_z",
                default_value="0.2",
                description="Z offset added to the clicked point for final grasp TCP pose.",
            ),
            DeclareLaunchArgument(
                "lift_distance_z",
                default_value="0.10",
                description="Vertical lift distance after closing the gripper.",
            ),
            DeclareLaunchArgument(
                "enforce_workspace_bounds",
                default_value="false",
                description="Reject transformed clicked points outside workspace_min/workspace_max.",
            ),
            DeclareLaunchArgument(
                "tcp_xyzrpy",
                default_value="[0.0, 0.0, 0.12, 0.0, 0.0, 0.0]",
                description="Tool Center Point offset as [x, y, z, roll, pitch, yaw].",
            ),
            DeclareLaunchArgument(
                "payload_mass",
                default_value="0.5",
                description="Payload mass in kg.",
            ),
            DeclareLaunchArgument(
                "payload_cog",
                default_value="[0.0, 0.0, 0.0]",
                description="Payload center of gravity as [x, y, z].",
            ),
            DeclareLaunchArgument(
                "use_gripper",
                default_value="false",
                description="Send Robotiq gripper commands during pick-place.",
            ),
            DeclareLaunchArgument(
                "gripper_action_name",
                default_value="/robotiq_gripper_controller/gripper_cmd",
                description="Gripper action server name.",
            ),
            dashboard_client,
            robot_state_helper,
            urscript_interface,
            rsp,
            TimerAction(
                period=5.0,
                actions=[
                    control_node,
                    ensure_ur_controllers,
                    ur_moveit,
                    realsense_camera,
                    get_object_pose,
                    real_click_pick_place,
                ],
            ),
        ]
    )
