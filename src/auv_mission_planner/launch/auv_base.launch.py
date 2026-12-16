import os

from auv_mission_planner.cameras import check_camera, required_cameras
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _start_cameras(context):
    """Open only the cameras this mission uses; refuse to start if one is missing."""
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    if not IfCondition(LaunchConfiguration("launch_vision")).evaluate(context):
        return []
    nodes = []
    for name in sorted(required_cameras(arg("mission_config"), arg("objective_id"))):
        source = arg("down_camera" if name == "bottom" else "front_camera")
        check_camera(name, source)
        nodes.append(Node(
            package="auv_vision",
            executable="camera_publisher",
            name=f"{name}_camera",
            output="screen",
            parameters=[{
                # Quoted so that an index such as 0 stays a string parameter
                "video_source": ParameterValue(source, value_type=str),
                "image_topic": f"/vision/{name}/image",
                "frame_id": f"{name}_camera",
            }],
        ))
    return nodes


def generate_launch_description():
    mission_config = DeclareLaunchArgument(
        "mission_config",
        default_value=os.path.join(
            get_package_share_directory("auv_mission_planner"),
            "mission_config.yaml",
        ),
    )
    serial_port = DeclareLaunchArgument(
        "serial_port",
        default_value="/dev/ttyTHS1",
        description="Jetson UART device connected to the Raspberry Pi",
    )
    serial_baud = DeclareLaunchArgument("serial_baud", default_value="460800")

    yolo_model_path = DeclareLaunchArgument("yolo_model_path", default_value="best.pt")
    yolo_conf = DeclareLaunchArgument("yolo_conf", default_value="0.45")
    yolo_device = DeclareLaunchArgument("yolo_device", default_value="0")
    use_remote_yolo = DeclareLaunchArgument("use_remote_yolo", default_value="true")
    inference_host = DeclareLaunchArgument("inference_host", default_value="127.0.0.1")
    inference_port = DeclareLaunchArgument("inference_port", default_value="8765")
    bin_class = DeclareLaunchArgument("bin_class", default_value="0")
    target_marker_class = DeclareLaunchArgument("target_marker_class", default_value="1")

    objective_id = DeclareLaunchArgument(
        "objective_id",
        default_value="",
        description="Open only the camera this objective needs (empty = all the mission needs)",
    )
    front_camera = DeclareLaunchArgument(
        "front_camera",
        default_value="/dev/auv_front_camera",
        description="Forward camera: device path (preferred), index, or video file",
    )
    down_camera = DeclareLaunchArgument(
        "down_camera",
        default_value="/dev/auv_down_camera",
        description="Downward camera: device path (preferred), index, or video file",
    )

    launch_bridge = DeclareLaunchArgument("launch_bridge", default_value="true")
    launch_guidance = DeclareLaunchArgument("launch_guidance", default_value="true")
    launch_payload = DeclareLaunchArgument("launch_payload", default_value="true")
    launch_vision = DeclareLaunchArgument("launch_vision", default_value="true")
    launch_yolo = DeclareLaunchArgument("launch_yolo", default_value="false")
    launch_bin_detection = DeclareLaunchArgument("launch_bin_detection", default_value="false")

    pi_bridge = Node(
        package="auv_navigation",
        executable="jetson_pi_bridge",
        name="jetson_pi_bridge",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_bridge")),
        parameters=[
            {
                "serial_port": LaunchConfiguration("serial_port"),
                "serial_baud": LaunchConfiguration("serial_baud"),
            }
        ],
    )

    guidance_config_arg = DeclareLaunchArgument(
        "guidance_config",
        default_value=os.path.join(
            get_package_share_directory("auv_guidance"), "config", "guidance_params.yaml"
        ),
        description="Guidance parameter YAML (also gives the vision node the target sizes)",
    )
    guidance_config = LaunchConfiguration("guidance_config")

    guidance = Node(
        package="auv_guidance",
        executable="guidance_servo_server",
        name="guidance_servo_server",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_guidance")),
        parameters=[guidance_config],
    )

    payload = Node(
        package="auv_actuation",
        executable="payload_action_server",
        name="payload_action_server",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_payload")),
        # Guidance has already held the vehicle on target, so act before it can drift off
        parameters=[{"stabilize_duration_sec": 0.1}],
    )

    detector = Node(
        package="auv_vision",
        executable="yolo_vision",
        name="yolo_vision_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_yolo")),
        parameters=[
            {
                "model_path": LaunchConfiguration("yolo_model_path"),
                "conf_threshold": LaunchConfiguration("yolo_conf"),
                "device": LaunchConfiguration("yolo_device"),
                "use_active_camera": True,
            }
        ],
    )

    remote_detector = Node(
        package="auv_vision",
        executable="object_detector",
        name="object_detector",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_remote_yolo")),
        parameters=[
            guidance_config,  # real sizes of the targets
            {
                "inference_host": LaunchConfiguration("inference_host"),
                "inference_port": LaunchConfiguration("inference_port"),
                "bin_class": LaunchConfiguration("bin_class"),
                "target_marker_class": LaunchConfiguration("target_marker_class"),
                "use_active_camera": True,
            }
        ],
    )

    bin_det = Node(
        package="auv_vision",
        executable="bin_detection",
        name="bin_detection_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_bin_detection")),
        parameters=[{"image_topic": "/vision/bottom/image"}],
    )

    return LaunchDescription(
        [
            mission_config,
            guidance_config_arg,
            serial_port,
            serial_baud,
            yolo_model_path,
            yolo_conf,
            yolo_device,
            use_remote_yolo,
            inference_host,
            inference_port,
            bin_class,
            target_marker_class,
            objective_id,
            front_camera,
            down_camera,
            launch_bridge,
            launch_guidance,
            launch_payload,
            launch_vision,
            launch_yolo,
            launch_bin_detection,
            OpaqueFunction(function=_start_cameras),  # first, so a missing camera stops everything
            pi_bridge,
            guidance,
            payload,
            detector,
            remote_detector,
            bin_det,
        ]
    )
