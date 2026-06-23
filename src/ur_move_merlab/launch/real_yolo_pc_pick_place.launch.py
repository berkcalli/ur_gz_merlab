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
    pc_publish_camera_tf_for_rviz = LaunchConfiguration("pc_publish_camera_tf_for_rviz")
    pc_camera_tf_child_frame = LaunchConfiguration("pc_camera_tf_child_frame")
    pc_minimize_symmetric_grasp_rotation = LaunchConfiguration(
        "pc_minimize_symmetric_grasp_rotation"
    )
    yolo_model_path = LaunchConfiguration("yolo_model_path")
    yolo_conf = LaunchConfiguration("yolo_conf")
    yolo_iou = LaunchConfiguration("yolo_iou")
    yolo_roi_xywh = LaunchConfiguration("yolo_roi_xywh")
    yolo_box_padding_px = LaunchConfiguration("yolo_box_padding_px")
    yolo_min_points_in_box = LaunchConfiguration("yolo_min_points_in_box")
    yolo_grasp_planner = LaunchConfiguration("yolo_grasp_planner")
    yolo_local_base_percentile = LaunchConfiguration("yolo_local_base_percentile")
    yolo_max_local_height = LaunchConfiguration("yolo_max_local_height")
    yolo_use_ransac_table_height = LaunchConfiguration("yolo_use_ransac_table_height")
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
    class_place_mode = LaunchConfiguration("class_place_mode")
    glass_place_translation = LaunchConfiguration("glass_place_translation")
    paper_place_translation = LaunchConfiguration("paper_place_translation")
    metal_place_translation = LaunchConfiguration("metal_place_translation")
    plastic_place_translation = LaunchConfiguration("plastic_place_translation")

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
            "launch_real_pc_pick_place": "false",
            "launch_real_yolo_pc_pick_place": "true",
            "initial_pose_xyzrpy": "[0.0, -0.451, 0.13, -0.707107, 0.707107, 0.0, 0.0]",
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
            "pc_publish_camera_tf_for_rviz": pc_publish_camera_tf_for_rviz,
            "pc_camera_tf_child_frame": pc_camera_tf_child_frame,
            "pc_minimize_symmetric_grasp_rotation": pc_minimize_symmetric_grasp_rotation,
            "yolo_model_path": yolo_model_path,
            "yolo_conf": yolo_conf,
            "yolo_iou": yolo_iou,
            "yolo_roi_xywh": yolo_roi_xywh,
            "yolo_box_padding_px": yolo_box_padding_px,
            "yolo_min_points_in_box": yolo_min_points_in_box,
            "yolo_grasp_planner": yolo_grasp_planner,
            "yolo_local_base_percentile": yolo_local_base_percentile,
            "yolo_max_local_height": yolo_max_local_height,
            "yolo_use_ransac_table_height": yolo_use_ransac_table_height,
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
                description="Use the Robotiq gripper during YOLO point-cloud pick-place.",
            ),
            DeclareLaunchArgument(
                "camera_offset_xyzrpy",
                default_value="[0.08, -0.065, 0.0, 0.0, 0.0, 1.57079632679]",
                description="Camera pose relative to tool0 as [x, y, z, roll, pitch, yaw].",
            ),
            DeclareLaunchArgument(
                "grasp_offset_z",
                default_value="0.15",
                description="Z offset added to the detected grasp point for final TCP pose.",
            ),
            DeclareLaunchArgument(
                "pc_max_objects",
                default_value="0",
                description="Maximum YOLO point-cloud pick-place cycles. Use 0 to continue until no graspable objects remain.",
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
                default_value="src/RecyclingRobot/Yolo/yolo23062026.pt",
                description="Path to the trained Ultralytics YOLO detection model.",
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
                "yolo_roi_xywh",
                default_value="[40.0, 0.0, 560.0, 410.0]",
                description="Image ROI for YOLO inference as [x, y, width, height]. Set width or height <= 0 to use the full image.",
            ),
            DeclareLaunchArgument(
                "yolo_box_padding_px",
                default_value="4.0",
                description="Pixel padding around YOLO boxes for point-cloud filtering.",
            ),
            DeclareLaunchArgument(
                "yolo_min_points_in_box",
                default_value="55",
                description="Minimum object-support point-cloud samples above the YOLO-box local base before using the full point-cloud grasp planner.",
            ),
            DeclareLaunchArgument(
                "yolo_grasp_planner",
                default_value="bbox_center_oriented",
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
                default_value="0.25",
                description="Objects below this local height use the thin-object table-clearance grasp depth.",
            ),
            DeclareLaunchArgument(
                "thin_object_table_clearance",
                default_value="0.175",
                description="TCP Z clearance above the local support height for thin-object grasps.",
            ),
            DeclareLaunchArgument(
                "robot_speed_scaling",
                default_value="0.9",
                description="MoveIt max velocity scaling factor for YOLO pick-place motions, in [0.0, 1.0].",
            ),
            DeclareLaunchArgument(
                "robot_acceleration_scaling",
                default_value="0.5",
                description="MoveIt max acceleration scaling factor for YOLO pick-place motions, in [0.0, 1.0].",
            ),
            DeclareLaunchArgument(
                "class_place_mode",
                default_value="absolute",
                description="Interpret class place targets as absolute base-frame XYZs or relative translations: absolute or translation.",
            ),
            DeclareLaunchArgument(
                "glass_place_translation",
                default_value="[0.38, -0.45, -0.0]",
                description="Glass place target. Absolute XYZ when class_place_mode:=absolute; otherwise relative translation.",
            ),
            DeclareLaunchArgument(
                "paper_place_translation",
                default_value="[-0.38, -0.45, -0.0]",
                description="Paper place target. Absolute XYZ when class_place_mode:=absolute; otherwise relative translation.",
            ),
            DeclareLaunchArgument(
                "metal_place_translation",
                default_value="[0.38, -0.76, -0.0]",
                description="Metal place target. Absolute XYZ when class_place_mode:=absolute; otherwise relative translation.",
            ),
            DeclareLaunchArgument(
                "plastic_place_translation",
                default_value="[-0.38, -0.76, -0.0]",
                description="Plastic place target. Absolute XYZ when class_place_mode:=absolute; otherwise relative translation.",
            ),
            real_stack,
        ]
    )
