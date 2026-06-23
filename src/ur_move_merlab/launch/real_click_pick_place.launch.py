from launch.conditions import IfCondition, UnlessCondition
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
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
    update_rate_config_file = LaunchConfiguration("update_rate_config_file")
    ros2_control_log_level = LaunchConfiguration("ros2_control_log_level")
    move_group_log_level = LaunchConfiguration("move_group_log_level")
    urscript_interface_log_level = LaunchConfiguration("urscript_interface_log_level")
    ensure_ur_controllers_log_level = LaunchConfiguration("ensure_ur_controllers_log_level")
    get_object_pose_log_level = LaunchConfiguration("get_object_pose_log_level")
    launch_rviz = LaunchConfiguration("launch_rviz")
    warehouse_sqlite_path = LaunchConfiguration("warehouse_sqlite_path")
    launch_servo = LaunchConfiguration("launch_servo")
    use_sim_time = LaunchConfiguration("use_sim_time")
    publish_robot_description_semantic = LaunchConfiguration(
        "publish_robot_description_semantic"
    )
    execute_motion = LaunchConfiguration("execute_motion")
    run_once = LaunchConfiguration("run_once")
    launch_real_click_pick_place = LaunchConfiguration("launch_real_click_pick_place")
    launch_real_pc_pick_place = LaunchConfiguration("launch_real_pc_pick_place")
    launch_real_yolo_pc_pick_place = LaunchConfiguration("launch_real_yolo_pc_pick_place")
    launch_get_object_pose = LaunchConfiguration("launch_get_object_pose")
    point_cloud_topic = LaunchConfiguration("point_cloud_topic")
    image_topic = LaunchConfiguration("image_topic")
    sample_point_topic = LaunchConfiguration("sample_point_topic")
    min_valid_depth = LaunchConfiguration("min_valid_depth")
    depth_search_radius_px = LaunchConfiguration("depth_search_radius_px")
    depth_debug_window_px = LaunchConfiguration("depth_debug_window_px")
    point_cloud_depth_axis = LaunchConfiguration("point_cloud_depth_axis")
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
    gripper_backend = LaunchConfiguration("gripper_backend")
    gripper_robot_ip = LaunchConfiguration("gripper_robot_ip")
    urscript_command_topic = LaunchConfiguration("urscript_command_topic")
    resend_robot_program_service = LaunchConfiguration("resend_robot_program_service")
    resend_robot_program_after_gripper = LaunchConfiguration(
        "resend_robot_program_after_gripper"
    )
    gripper_action_name = LaunchConfiguration("gripper_action_name")
    gripper_open_position = LaunchConfiguration("gripper_open_position")
    gripper_closed_position = LaunchConfiguration("gripper_closed_position")
    launch_realsense = LaunchConfiguration("launch_realsense")
    pc_pipeline_start_delay_sec = LaunchConfiguration("pc_pipeline_start_delay_sec")
    pc_max_objects = LaunchConfiguration("pc_max_objects")
    pc_voxel_leaf_size = LaunchConfiguration("pc_voxel_leaf_size")
    pc_plane_distance_threshold = LaunchConfiguration("pc_plane_distance_threshold")
    pc_cluster_tolerance = LaunchConfiguration("pc_cluster_tolerance")
    pc_object_min_height = LaunchConfiguration("pc_object_min_height")
    pc_object_max_height = LaunchConfiguration("pc_object_max_height")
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
    yolo_model_path = LaunchConfiguration("yolo_model_path")
    yolo_imgsz = LaunchConfiguration("yolo_imgsz")
    yolo_conf = LaunchConfiguration("yolo_conf")
    yolo_iou = LaunchConfiguration("yolo_iou")
    yolo_class_names = LaunchConfiguration("yolo_class_names")
    yolo_allowed_classes = LaunchConfiguration("yolo_allowed_classes")
    yolo_roi_xywh = LaunchConfiguration("yolo_roi_xywh")
    yolo_box_padding_px = LaunchConfiguration("yolo_box_padding_px")
    yolo_min_points_in_box = LaunchConfiguration("yolo_min_points_in_box")
    yolo_grasp_planner = LaunchConfiguration("yolo_grasp_planner")
    yolo_local_base_percentile = LaunchConfiguration("yolo_local_base_percentile")
    yolo_max_local_height = LaunchConfiguration("yolo_max_local_height")
    yolo_use_ransac_table_height = LaunchConfiguration("yolo_use_ransac_table_height")
    yolo_prefer_high_confidence = LaunchConfiguration("yolo_prefer_high_confidence")
    parallel_jaw_angle_samples = LaunchConfiguration("parallel_jaw_angle_samples")
    parallel_jaw_line_samples = LaunchConfiguration("parallel_jaw_line_samples")
    parallel_jaw_min_width = LaunchConfiguration("parallel_jaw_min_width")
    parallel_jaw_max_width = LaunchConfiguration("parallel_jaw_max_width")
    parallel_jaw_contact_band = LaunchConfiguration("parallel_jaw_contact_band")
    parallel_jaw_line_band = LaunchConfiguration("parallel_jaw_line_band")
    thin_object_grasp_enabled = LaunchConfiguration("thin_object_grasp_enabled")
    thin_object_height_threshold = LaunchConfiguration("thin_object_height_threshold")
    thin_object_table_clearance = LaunchConfiguration("thin_object_table_clearance")
    robot_speed_scaling = LaunchConfiguration("robot_speed_scaling")
    robot_acceleration_scaling = LaunchConfiguration("robot_acceleration_scaling")
    yolo_grasp_marker_topic = LaunchConfiguration("yolo_grasp_marker_topic")
    class_place_mode = LaunchConfiguration("class_place_mode")
    glass_place_translation = LaunchConfiguration("glass_place_translation")
    paper_place_translation = LaunchConfiguration("paper_place_translation")
    metal_place_translation = LaunchConfiguration("metal_place_translation")
    plastic_place_translation = LaunchConfiguration("plastic_place_translation")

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
            update_rate_config_file,
            ParameterFile(controllers_file, allow_substs=True),
            robot_description,
        ],
        output="screen",
        respawn=True,
        respawn_delay=3.0,
        arguments=["--ros-args", "--log-level", ros2_control_log_level],
        emulate_tty=True,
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
        emulate_tty=True,
        parameters=[
            {"headless_mode": headless_mode},
            {"robot_ip": robot_ip},
        ],
        condition=UnlessCondition(use_mock_hardware),
    )

    urscript_interface = Node(
        package="ur_robot_driver",
        executable="urscript_interface",
        output="log",
        parameters=[{"robot_ip": robot_ip}],
        arguments=["--ros-args", "--log-level", urscript_interface_log_level],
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
        emulate_tty=True,
        parameters=[
            {
                "controllers": [
                    "joint_state_broadcaster",
                    "io_and_status_controller",
                    "scaled_joint_trajectory_controller",
                    "tcp_pose_broadcaster",
                ],
                "controller_manager": "/controller_manager",
                "retry_period_sec": 2.0,
                "service_timeout_sec": 1.0,
            }
        ],
        arguments=["--ros-args", "--log-level", ensure_ur_controllers_log_level],
    )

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

    realsense_camera = GroupAction(
        scoped=True,
        forwarding=False,
        actions=[
            IncludeLaunchDescription(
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
                    ("depth_module.depth_profile", "640x480x15"),
                    ("rgb_camera.color_profile", "640x480x15"),
                    ("enable_infra", "false"),
                    ("enable_infra1", "false"),
                    ("enable_infra2", "false"),
                    ("enable_gyro", "false"),
                    ("enable_accel", "false"),
                    ("enable_motion", "false"),
                    ("align_depth.enable", "true"),
                    ("pointcloud.enable", "true"),
                    ("pointcloud.stream_filter", "2"),
                    ("pointcloud.allow_no_texture_points", "true"),
                    ("pointcloud.ordered_pc", "true"),
                    ("publish_tf", "false"),
                    ("log_level", "warn"),
                ],
            )
        ],
        condition=IfCondition(launch_realsense),
    )

    get_object_pose = Node(
        package="ur_move_merlab",
        executable="get_object_pose",
        output="log",
        condition=IfCondition(launch_get_object_pose),
        arguments=["--ros-args", "--log-level", get_object_pose_log_level],
        parameters=[
            {
                "point_cloud_topic": point_cloud_topic,
                "image_topic": image_topic,
                "sample_point_topic": sample_point_topic,
                "min_valid_depth": min_valid_depth,
                "depth_search_radius_px": depth_search_radius_px,
                "depth_debug_window_px": depth_debug_window_px,
                "point_cloud_depth_axis": point_cloud_depth_axis,
            }
        ],
    )

    real_click_pick_place = Node(
        package="ur_move_merlab",
        executable="real_click_pick_place",
        output="screen",
        emulate_tty=True,
        condition=IfCondition(launch_real_click_pick_place),
        parameters=[
            {
                "execute_motion": execute_motion,
                "run_once": run_once,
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
                "gripper_backend": gripper_backend,
                "gripper_robot_ip": gripper_robot_ip,
                "urscript_command_topic": urscript_command_topic,
                "resend_robot_program_service": resend_robot_program_service,
                "resend_robot_program_after_gripper": resend_robot_program_after_gripper,
                "gripper_action_name": gripper_action_name,
                "gripper_open_position": gripper_open_position,
                "gripper_closed_position": gripper_closed_position,
            }
        ],
    )

    real_pc_pick_place = Node(
        package="ur_move_merlab",
        executable="real_pc_pick_place",
        output="screen",
        emulate_tty=True,
        condition=IfCondition(launch_real_pc_pick_place),
        parameters=[
            {
                "execute_motion": execute_motion,
                "run_once": run_once,
                "point_cloud_topic": point_cloud_topic,
                "image_topic": "/camera/camera/color/image_raw",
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
                "gripper_backend": gripper_backend,
                "gripper_robot_ip": gripper_robot_ip,
                "urscript_command_topic": urscript_command_topic,
                "resend_robot_program_service": resend_robot_program_service,
                "resend_robot_program_after_gripper": resend_robot_program_after_gripper,
                "gripper_action_name": gripper_action_name,
                "gripper_open_position": gripper_open_position,
                "gripper_closed_position": gripper_closed_position,
                "pipeline_start_delay_sec": pc_pipeline_start_delay_sec,
                "max_objects": pc_max_objects,
                "voxel_leaf_size": pc_voxel_leaf_size,
                "plane_distance_threshold": pc_plane_distance_threshold,
                "cluster_tolerance": pc_cluster_tolerance,
                "object_min_height": pc_object_min_height,
                "object_max_height": pc_object_max_height,
                "gripper_closing_axis": pc_gripper_closing_axis,
                "table_min_x": pc_table_min_x,
                "table_max_x": pc_table_max_x,
                "table_min_y": pc_table_min_y,
                "table_max_y": pc_table_max_y,
                "display_grasp": pc_display_grasp,
                "display_plane_debug": pc_display_plane_debug,
                "publish_grasp_markers": pc_publish_grasp_markers,
                "grasp_marker_topic": pc_grasp_marker_topic,
                "publish_camera_tf_for_rviz": pc_publish_camera_tf_for_rviz,
                "camera_tf_child_frame": pc_camera_tf_child_frame,
                "minimize_symmetric_grasp_rotation": pc_minimize_symmetric_grasp_rotation,
            }
        ],
    )

    real_yolo_pc_pick_place = Node(
        package="ur_move_merlab",
        executable="real_yolo_pc_pick_place",
        output="screen",
        emulate_tty=True,
        condition=IfCondition(launch_real_yolo_pc_pick_place),
        parameters=[
            {
                "execute_motion": execute_motion,
                "run_once": run_once,
                "point_cloud_topic": point_cloud_topic,
                "image_topic": "/camera/camera/color/image_raw",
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
                "gripper_backend": gripper_backend,
                "gripper_robot_ip": gripper_robot_ip,
                "urscript_command_topic": urscript_command_topic,
                "resend_robot_program_service": resend_robot_program_service,
                "resend_robot_program_after_gripper": resend_robot_program_after_gripper,
                "gripper_action_name": gripper_action_name,
                "gripper_open_position": gripper_open_position,
                "gripper_closed_position": gripper_closed_position,
                "pipeline_start_delay_sec": pc_pipeline_start_delay_sec,
                "max_objects": pc_max_objects,
                "voxel_leaf_size": pc_voxel_leaf_size,
                "plane_distance_threshold": pc_plane_distance_threshold,
                "cluster_tolerance": pc_cluster_tolerance,
                "object_min_height": pc_object_min_height,
                "object_max_height": pc_object_max_height,
                "gripper_closing_axis": pc_gripper_closing_axis,
                "table_min_x": pc_table_min_x,
                "table_max_x": pc_table_max_x,
                "table_min_y": pc_table_min_y,
                "table_max_y": pc_table_max_y,
                "display_grasp": pc_display_grasp,
                "display_plane_debug": pc_display_plane_debug,
                "publish_grasp_markers": pc_publish_grasp_markers,
                "grasp_marker_topic": yolo_grasp_marker_topic,
                "publish_camera_tf_for_rviz": pc_publish_camera_tf_for_rviz,
                "camera_tf_child_frame": pc_camera_tf_child_frame,
                "minimize_symmetric_grasp_rotation": pc_minimize_symmetric_grasp_rotation,
                "yolo_model_path": yolo_model_path,
                "yolo_imgsz": yolo_imgsz,
                "yolo_conf": yolo_conf,
                "yolo_iou": yolo_iou,
                "yolo_class_names": yolo_class_names,
                "yolo_allowed_classes": yolo_allowed_classes,
                "yolo_roi_xywh": yolo_roi_xywh,
                "yolo_box_padding_px": yolo_box_padding_px,
                "yolo_min_points_in_box": yolo_min_points_in_box,
                "yolo_grasp_planner": yolo_grasp_planner,
                "yolo_local_base_percentile": yolo_local_base_percentile,
                "yolo_max_local_height": yolo_max_local_height,
                "yolo_use_ransac_table_height": yolo_use_ransac_table_height,
                "yolo_prefer_high_confidence": yolo_prefer_high_confidence,
                "parallel_jaw_angle_samples": parallel_jaw_angle_samples,
                "parallel_jaw_line_samples": parallel_jaw_line_samples,
                "parallel_jaw_min_width": parallel_jaw_min_width,
                "parallel_jaw_max_width": parallel_jaw_max_width,
                "parallel_jaw_contact_band": parallel_jaw_contact_band,
                "parallel_jaw_line_band": parallel_jaw_line_band,
                "thin_object_grasp_enabled": thin_object_grasp_enabled,
                "thin_object_height_threshold": thin_object_height_threshold,
                "thin_object_table_clearance": thin_object_table_clearance,
                "robot_speed_scaling": robot_speed_scaling,
                "robot_acceleration_scaling": robot_acceleration_scaling,
                "class_place_mode": class_place_mode,
                "glass_place_translation": glass_place_translation,
                "paper_place_translation": paper_place_translation,
                "metal_place_translation": metal_place_translation,
                "plastic_place_translation": plastic_place_translation,
            }
        ],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1"),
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
                "update_rate_config_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("ur_robot_driver"),
                        "config",
                        PythonExpression(["'", ur_type, "_update_rate.yaml'"]),
                    ]
                ),
                description="UR controller manager update-rate YAML file.",
            ),
            DeclareLaunchArgument(
                "ros2_control_log_level",
                default_value="warn",
                description="Log level for ros2_control_node.",
            ),
            DeclareLaunchArgument(
                "move_group_log_level",
                default_value="warn",
                description="Reserved for future MoveIt log-level tuning; upstream launch is used for stability.",
            ),
            DeclareLaunchArgument(
                "urscript_interface_log_level",
                default_value="warn",
                description="Log level for ur_robot_driver urscript_interface.",
            ),
            DeclareLaunchArgument(
                "ensure_ur_controllers_log_level",
                default_value="warn",
                description="Log level for the controller activation helper.",
            ),
            DeclareLaunchArgument(
                "get_object_pose_log_level",
                default_value="warn",
                description="Log level for the clicked image to PointStamped helper.",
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
                "run_once",
                default_value="false",
                description="Stop accepting clicked points after one successful pick-place cycle.",
            ),
            DeclareLaunchArgument(
                "launch_real_click_pick_place",
                default_value="true",
                description="Launch the clicked-point real pick-place node.",
            ),
            DeclareLaunchArgument(
                "launch_real_pc_pick_place",
                default_value="false",
                description="Launch the real point-cloud grasp detection pick-place node.",
            ),
            DeclareLaunchArgument(
                "launch_real_yolo_pc_pick_place",
                default_value="false",
                description="Launch the YOLO-guided real point-cloud pick-place node.",
            ),
            DeclareLaunchArgument(
                "launch_realsense",
                default_value="true",
                description="Launch the RealSense camera node.",
            ),
            DeclareLaunchArgument(
                "launch_get_object_pose",
                default_value="true",
                description="Launch the image click to PointStamped node.",
            ),
            DeclareLaunchArgument(
                "pc_pipeline_start_delay_sec",
                default_value="8.0",
                description="Delay before starting point-cloud grasp detection.",
            ),
            DeclareLaunchArgument(
                "pc_max_objects",
                default_value="1",
                description="Maximum number of point-cloud pick-place cycles. Use 0 to continue until no graspable objects remain.",
            ),
            DeclareLaunchArgument(
                "pc_voxel_leaf_size",
                default_value="0.006",
                description="Point-cloud voxel downsample leaf size.",
            ),
            DeclareLaunchArgument(
                "pc_plane_distance_threshold",
                default_value="0.015",
                description="RANSAC inlier distance threshold for the fitted table plane.",
            ),
            DeclareLaunchArgument(
                "pc_cluster_tolerance",
                default_value="0.045",
                description="XY cluster tolerance for point-cloud object segmentation.",
            ),
            DeclareLaunchArgument(
                "pc_object_min_height",
                default_value="0.025",
                description="Minimum object height above fitted table plane.",
            ),
            DeclareLaunchArgument(
                "pc_object_max_height",
                default_value="0.35",
                description="Maximum object height above fitted table plane.",
            ),
            DeclareLaunchArgument(
                "pc_gripper_closing_axis",
                default_value="+y",
                description="Tool axis that closes across the detected short object axis: x, +y, -x, or -y.",
            ),
            DeclareLaunchArgument(
                "pc_table_min_x",
                default_value="-0.85",
                description="Point-cloud workspace minimum x in robot base frame.",
            ),
            DeclareLaunchArgument(
                "pc_table_max_x",
                default_value="0.85",
                description="Point-cloud workspace maximum x in robot base frame.",
            ),
            DeclareLaunchArgument(
                "pc_table_min_y",
                default_value="-0.45",
                description="Point-cloud workspace minimum y in robot base frame.",
            ),
            DeclareLaunchArgument(
                "pc_table_max_y",
                default_value="0.45",
                description="Point-cloud workspace maximum y in robot base frame.",
            ),
            DeclareLaunchArgument(
                "pc_display_grasp",
                default_value="true",
                description="Display the selected point-cloud grasp in an OpenCV image overlay.",
            ),
            DeclareLaunchArgument(
                "pc_display_plane_debug",
                default_value="true",
                description="Display the fitted table plane and height-filtered object points in an OpenCV image overlay.",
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
            DeclareLaunchArgument(
                "yolo_model_path",
                default_value="src/RecyclingRobot/Yolo/best.pt",
                description="Path to the trained Ultralytics YOLO detection model.",
            ),
            DeclareLaunchArgument(
                "yolo_imgsz",
                default_value="640",
                description="YOLO inference image size.",
            ),
            DeclareLaunchArgument(
                "yolo_conf",
                default_value="0.25",
                description="YOLO confidence threshold.",
            ),
            DeclareLaunchArgument(
                "yolo_iou",
                default_value="0.45",
                description="YOLO NMS IoU threshold.",
            ),
            DeclareLaunchArgument(
                "yolo_class_names",
                default_value="['glass', 'metal', 'paper', 'plastic']",
                description="Fallback class names by YOLO class index.",
            ),
            DeclareLaunchArgument(
                "yolo_allowed_classes",
                default_value="['glass', 'paper', 'metal', 'plastic']",
                description="YOLO class names allowed for grasping.",
            ),
            DeclareLaunchArgument(
                "yolo_roi_xywh",
                default_value="[15.0, 15.0, 610.0, 450.0]",
                description="Image ROI for YOLO inference as [x, y, width, height]. Set width or height <= 0 to use the full image.",
            ),
            DeclareLaunchArgument(
                "yolo_box_padding_px",
                default_value="4.0",
                description="Pixel padding applied around each YOLO box before filtering point-cloud samples.",
            ),
            DeclareLaunchArgument(
                "yolo_min_points_in_box",
                default_value="35",
                description="Minimum object-support point-cloud samples above the YOLO-box local base before using the full point-cloud grasp planner.",
            ),
            DeclareLaunchArgument(
                "yolo_grasp_planner",
                default_value="pca",
                description="YOLO grasp planner: pca, bbox_narrow_side, parallel_jaw_fit, real_pc_pca, or bbox_center_oriented.",
            ),
            DeclareLaunchArgument(
                "yolo_local_base_percentile",
                default_value="5.0",
                description="Percentile of YOLO-box point Z values used as the local support/base height.",
            ),
            DeclareLaunchArgument(
                "yolo_max_local_height",
                default_value="0.50",
                description="Maximum point height above the YOLO-box local base kept for grasp fitting.",
            ),
            DeclareLaunchArgument(
                "yolo_use_ransac_table_height",
                default_value="true",
                description="Use a RANSAC table plane as the Z reference for thin-object grasp clearance.",
            ),
            DeclareLaunchArgument(
                "yolo_prefer_high_confidence",
                default_value="true",
                description="Choose detections by YOLO confidence before point-cloud grasp score.",
            ),
            DeclareLaunchArgument(
                "parallel_jaw_angle_samples",
                default_value="18",
                description="Number of XY grasp-axis angles sampled by yolo_grasp_planner:=parallel_jaw_fit.",
            ),
            DeclareLaunchArgument(
                "parallel_jaw_line_samples",
                default_value="1",
                description="Deprecated; parallel_jaw_fit samples only the centerline per angle.",
            ),
            DeclareLaunchArgument(
                "parallel_jaw_min_width",
                default_value="0.005",
                description="Minimum object width, in meters, accepted by the parallel-jaw fit planner.",
            ),
            DeclareLaunchArgument(
                "parallel_jaw_max_width",
                default_value="0.085",
                description="Maximum object width, in meters, accepted by the parallel-jaw fit planner.",
            ),
            DeclareLaunchArgument(
                "parallel_jaw_contact_band",
                default_value="0.012",
                description="Meters around each candidate jaw contact used to score opposing surface support.",
            ),
            DeclareLaunchArgument(
                "parallel_jaw_line_band",
                default_value="0.030",
                description="Half-width, in meters, of the point strip scored around each candidate grasp line.",
            ),
            DeclareLaunchArgument(
                "thin_object_grasp_enabled",
                default_value="true",
                description="Clamp grasp depth for very thin YOLO-detected objects.",
            ),
            DeclareLaunchArgument(
                "thin_object_height_threshold",
                default_value="0.035",
                description="Objects below this local height use the thin-object table-clearance grasp depth.",
            ),
            DeclareLaunchArgument(
                "thin_object_table_clearance",
                default_value="0.005",
                description="TCP Z clearance above the local support height for thin-object grasps.",
            ),
            DeclareLaunchArgument(
                "robot_speed_scaling",
                default_value="0.1",
                description="MoveIt max velocity scaling factor for YOLO pick-place motions, in [0.0, 1.0].",
            ),
            DeclareLaunchArgument(
                "robot_acceleration_scaling",
                default_value="0.2",
                description="MoveIt max acceleration scaling factor for YOLO pick-place motions, in [0.0, 1.0].",
            ),
            DeclareLaunchArgument(
                "yolo_grasp_marker_topic",
                default_value="/real_yolo_pc_pick_place/grasp_markers",
                description="MarkerArray topic for YOLO-guided point-cloud grasp visualization.",
            ),
            DeclareLaunchArgument(
                "class_place_mode",
                default_value="translation",
                description="Interpret class place targets as relative translations or absolute base-frame XYZs: translation or absolute.",
            ),
            DeclareLaunchArgument(
                "glass_place_translation",
                default_value="[0.25, -0.18, 0.0]",
                description="Glass place target. Relative translation by default; absolute XYZ when class_place_mode:=absolute.",
            ),
            DeclareLaunchArgument(
                "paper_place_translation",
                default_value="[0.25, -0.06, 0.0]",
                description="Paper place target. Relative translation by default; absolute XYZ when class_place_mode:=absolute.",
            ),
            DeclareLaunchArgument(
                "metal_place_translation",
                default_value="[0.25, 0.06, 0.0]",
                description="Metal place target. Relative translation by default; absolute XYZ when class_place_mode:=absolute.",
            ),
            DeclareLaunchArgument(
                "plastic_place_translation",
                default_value="[0.25, 0.18, 0.0]",
                description="Plastic place target. Relative translation by default; absolute XYZ when class_place_mode:=absolute.",
            ),
            DeclareLaunchArgument(
                "point_cloud_topic",
                default_value="/camera/camera/depth/color/points",
                description="RealSense registered point cloud topic.",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/camera/camera/aligned_depth_to_color/image_raw",
                description="RealSense aligned depth-to-color image topic used for clicking.",
            ),
            DeclareLaunchArgument(
                "sample_point_topic",
                default_value="/sample_point",
                description="Clicked 3D point topic published by get_object_pose.",
            ),
            DeclareLaunchArgument(
                "min_valid_depth",
                default_value="0.05",
                description="Minimum accepted clicked point depth/range in meters.",
            ),
            DeclareLaunchArgument(
                "depth_search_radius_px",
                default_value="8",
                description="Pixel radius used to find a nearby valid depth sample around the clicked pixel.",
            ),
            DeclareLaunchArgument(
                "depth_debug_window_px",
                default_value="20",
                description="Pixel radius used for clicked-point depth diagnostics when no valid sample is found.",
            ),
            DeclareLaunchArgument(
                "point_cloud_depth_axis",
                default_value="z",
                description="Point cloud depth/range axis used for clicked-point validation: x, y, z, or range.",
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
                default_value="[0.12, -0.005, 0.0, 0.0, 0.0, 1.57079632679]",
                description="Camera pose relative to tool0 as [x, y, z, roll, pitch, yaw]. Default includes a +90 degree yaw about tool0 +Z.",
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
                "gripper_backend",
                default_value="urx",
                description="Gripper control backend: urx for UR-controller Robotiq scripts, or action for a ROS GripperCommand action server.",
            ),
            DeclareLaunchArgument(
                "gripper_robot_ip",
                default_value=robot_ip,
                description="UR controller IP address kept for compatibility with older direct-URX gripper wiring.",
            ),
            DeclareLaunchArgument(
                "urscript_command_topic",
                default_value="/urscript_interface/script_command",
                description="std_msgs/String topic consumed by ur_robot_driver urscript_interface for Robotiq URScript commands.",
            ),
            DeclareLaunchArgument(
                "resend_robot_program_service",
                default_value="/io_and_status_controller/resend_robot_program",
                description="Service used to restart UR External Control after an interrupting Robotiq URScript command.",
            ),
            DeclareLaunchArgument(
                "resend_robot_program_after_gripper",
                default_value="true",
                description="Call resend_robot_program after each URScript gripper command.",
            ),
            DeclareLaunchArgument(
                "gripper_action_name",
                default_value="/robotiq_gripper_controller/gripper_cmd",
                description="Gripper action server name when gripper_backend:=action.",
            ),
            DeclareLaunchArgument(
                "gripper_open_position",
                default_value="0.0",
                description="Robotiq gripper open command position.",
            ),
            DeclareLaunchArgument(
                "gripper_closed_position",
                default_value="0.4",
                description="Robotiq gripper closed command position.",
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
                    real_pc_pick_place,
                    real_yolo_pc_pick_place,
                ],
            ),
        ]
    )
