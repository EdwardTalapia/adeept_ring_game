"""ADEEPT ring game: ONE launch file for the whole system.

  ros2 launch adeept_game game.launch.py                          # mock arm, Xbox input
  ros2 launch adeept_game game.launch.py mock:=false armed:=true port:=/dev/ttyUSB0
  ros2 launch adeept_game game.launch.py input:=none              # drive with /game/* topics

Starts:
  ros2/adeept_hardware          serial_bridge            /arm/joint_command -> servos -> /joint_states
  adeept_urdf (+ this pkg)      robot_state_publisher x2 solid arm + see-through preview arm, tip frames
  RVIZ/src                      target_marker.py         ring marker
                                score_tracker.py         hit detection -> /score
  simple_arm_controller_interface/scripts
                                xbox_teleop.py           Xbox sticks -> /arm_controller/joint_trajectory
  adeept_game                   game_coordinator         glue (see game_coordinator.py)
  rviz2                         config/game.rviz

The RVIZ and simple_arm_controller_interface folders are not ROS packages, so
their scripts are run in place from the repo checkout. The repo root is found
from this file's real path (works with colcon --symlink-install) or from the
repo_root argument / ADEEPT_GAME_ROOT environment variable.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def find_repo_root():
    candidates = [
        os.environ.get("ADEEPT_GAME_ROOT", ""),
        # <root>/adeept_game/launch/game.launch.py
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))),
        "/workspace/src/adeept_game_repo",
    ]
    for c in candidates:
        if c and os.path.isdir(os.path.join(c, "RVIZ", "src")):
            return c
    raise RuntimeError(
        "cannot find the repo root (folder containing RVIZ/ and simple_arm_controller_interface/). "
        "Build with --symlink-install or set ADEEPT_GAME_ROOT.")


def generate_launch_description():
    root = find_repo_root()
    rviz_dir = os.path.join(root, "RVIZ", "src")
    teleop_script = os.path.join(root, "simple_arm_controller_interface", "scripts", "xbox_teleop.py")

    game_share = get_package_share_directory("adeept_game")
    urdf_share = get_package_share_directory("adeept_urdf")
    with open(os.path.join(urdf_share, "urdf", "AdeeptURDF.SLDASM.urdf")) as f:
        robot_description = f.read()
    default_cal = os.path.join(get_package_share_directory("adeept_hardware"),
                               "config", "servo_calibration.yaml")

    cal = LaunchConfiguration("calibration_file")
    tip = [LaunchConfiguration("tip_x"), LaunchConfiguration("tip_y"), LaunchConfiguration("tip_z")]
    tip_parent = LaunchConfiguration("tip_parent")

    def static_tf(parent, child, xyz=("0", "0", "0"), name=None):
        return Node(package="tf2_ros", executable="static_transform_publisher", name=name,
                    arguments=["--x", xyz[0], "--y", xyz[1], "--z", xyz[2],
                               "--frame-id", parent, "--child-frame-id", child])

    def script(path, *extra, condition=None):
        # SDL_AUDIODRIVER=dummy: pygame (teleop) otherwise spams ALSA errors in the container
        return ExecuteProcess(cmd=["python3", path, *extra], output="screen", condition=condition,
                              additional_env={"SDL_AUDIODRIVER": "dummy"})

    return LaunchDescription([
        # ---------------------------------------------------------- arguments
        DeclareLaunchArgument("mock", default_value="true",
                              description="true = no hardware, bridge simulates every joint"),
        DeclareLaunchArgument("armed", default_value="false",
                              description="must be true (with mock:=false) to open the serial port"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("calibration_file", default_value=default_cal),
        DeclareLaunchArgument("input", default_value="xbox", choices=["xbox", "none"],
                              description="xbox = start xbox_teleop.py; none = use /game/* or keyboard_teleop"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("ring_file", default_value=os.path.join(game_share, "config", "game_ring.yaml")),
        DeclareLaunchArgument("move_ring", default_value="every_shot",
                              choices=["every_shot", "hit", "never"],
                              description="when the ring jumps to a new random spot"),
        # Scoring point on the gripper, relative to tip_parent. Default = A4 finger
        # joint origin; measure the real fingertip and override.
        DeclareLaunchArgument("tip_parent", default_value="A3"),
        DeclareLaunchArgument("tip_x", default_value="0.0155"),
        DeclareLaunchArgument("tip_y", default_value="-0.0082"),
        DeclareLaunchArgument("tip_z", default_value="0.0342"),

        LogInfo(msg=f"[adeept_game] repo root: {root}"),

        # --------------------------------------------- servo hardware (ros2/)
        Node(package="adeept_hardware", executable="serial_bridge", output="screen",
             parameters=[{
                 "calibration_file": cal,
                 "mock": ParameterValue(LaunchConfiguration("mock"), value_type=bool),
                 "armed": ParameterValue(LaunchConfiguration("armed"), value_type=bool),
                 "port": LaunchConfiguration("port"),
             }]),

        # -------------------------------------- robot models (real + preview)
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace="preview",
             parameters=[{"robot_description": robot_description, "frame_prefix": "preview/"}]),
        static_tf("base_link", "preview/base_link", name="preview_aligner"),
        # score_tracker.py looks up base_link -> end_effector_link; the URDF has no such
        # link, so add it here instead of editing the URDF repo.
        static_tf(tip_parent, "end_effector_link", tip, name="tip_frame"),
        static_tf(["preview/", tip_parent], "preview/end_effector_link", tip, name="preview_tip_frame"),

        # ------------------------------------------------ game (RVIZ repo)
        script(os.path.join(rviz_dir, "target_marker.py"),
               "--ros-args", "--params-file", LaunchConfiguration("ring_file")),
        script(os.path.join(rviz_dir, "score_tracker.py")),

        # -------------------------------- teleop (simple_arm_controller_interface)
        script(teleop_script, condition=LaunchConfigurationEquals("input", "xbox")),

        # ------------------------------------------------------ orchestrator
        Node(package="adeept_game", executable="game_coordinator", output="screen",
             parameters=[{
                 "calibration_file": cal,
                 "move_ring": LaunchConfiguration("move_ring"),
                 # teleop joint_1..4 -> A0, A1, A2, A5. Sign -1 on the gripper: the teleop
                 # sends + for RT ("close"), but in the URDF/calibration A5 + = open.
                 "input_scale": [1.0, 1.0, 1.0, -1.0],
             }]),

        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(game_share, "config", "game.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
