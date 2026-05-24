import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    dave_demos_share = get_package_share_directory("dave_demos")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")
    dave_robot_models_share = get_package_share_directory("dave_robot_models")
    sualti_bringup_share = get_package_share_directory("sualti_bringup")

    world_launch = os.path.join(dave_demos_share, "launch", "dave_world.launch.py")
    spawn_launch = os.path.join(ros_gz_sim_share, "launch", "gz_spawn_model.launch.py")
    bluerov_model = os.path.join(dave_robot_models_share, "description", "bluerov2", "model.sdf")
    robot_config = os.path.join(dave_robot_models_share, "config", "bluerov2", "robot_config.py")
    models_path = os.path.join(sualti_bringup_share, "models")

    existing_gz_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    new_gz_path = models_path + (":" + existing_gz_path if existing_gz_path else "")

    rov_x = LaunchConfiguration("rov_x")
    rov_y = LaunchConfiguration("rov_y")
    rov_z = LaunchConfiguration("rov_z")

    return LaunchDescription([
        DeclareLaunchArgument("rov_x", default_value="21.0"),
        DeclareLaunchArgument("rov_y", default_value="4.0"),
        DeclareLaunchArgument("rov_z", default_value="-92.0"),

        # Parkur modelini Gazebo'nun bulabilmesi için resource path ayarla
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", new_gz_path),

        # 1) DAVE ocean world
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(world_launch),
            launch_arguments={"world_name": "dave_ocean_waves"}.items()
        ),

        # 2) BlueROV2 spawn
        TimerAction(
            period=6.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(spawn_launch),
                    launch_arguments={
                        "world": "oceans_waves",
                        "file": bluerov_model,
                        "entity_name": "bluerov2",
                        "x": rov_x,
                        "y": rov_y,
                        "z": rov_z,
                    }.items()
                )
            ]
        ),

        # 3) ArduSub + MAVROS + DAVE teleop
        # IncludeLaunchDescription yerine ExecuteProcess — launch arg gecisi icin
        TimerAction(
            period=11.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        "bash", "-lc",
                        (
                            "source ~/.bashrc && "
                            "source /opt/ros/jazzy/setup.bash && "
                            f"ros2 launch {robot_config} "
                            "namespace:=bluerov2 "
                            "use_ardusub:=true "
                            "use_teleop:=true "
                            "use_web_joystick:=false "
                            "open_qgc:=false "
                            "open_virtual_joystick:=false "
                            "zoom_camera:=false"
                        )
                    ],
                    output="screen"
                )
            ]
        ),

        # 4) Fiziksel joystick node
        TimerAction(
            period=18.0,
            actions=[
                Node(
                    package="joy",
                    executable="joy_node",
                    name="joy_node",
                    output="screen",
                    parameters=[{
                        "device_id": 0,
                        "deadzone": 0.08,
                        "autorepeat_rate": 20.0,
                    }]
                )
            ]
        ),

        # 5) Kamera bridge
        TimerAction(
            period=18.0,
            actions=[
                Node(
                    package="ros_gz_bridge",
                    executable="parameter_bridge",
                    name="gorev1_camera_bridge",
                    output="screen",
                    arguments=[
                        "/model/bluerov2/camera@sensor_msgs/msg/Image@gz.msgs.Image",
                        "/sim_underwater_camera/image@sensor_msgs/msg/Image@gz.msgs.Image",
                        "/sim_underwater_camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo",
                    ]
                )
            ]
        ),

        # 6) MAVROS hazir olunca ALT_HOLD + ARM
        TimerAction(
            period=35.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        "bash", "-lc",
                        (
                            "source ~/.bashrc && "
                            "source /opt/ros/jazzy/setup.bash && "
                            "echo '[sualti_bringup] MAVROS servisleri bekleniyor...' && "
                            "until ros2 service list | grep -q /mavros/set_mode; do sleep 1; done && "
                            "until ros2 service list | grep -q /mavros/cmd/arming; do sleep 1; done && "
                            "echo '[sualti_bringup] /mavros/state bekleniyor...' && "
                            "until ros2 topic echo --once /mavros/state >/tmp/gorev1_mavros_state.txt 2>/dev/null; do sleep 1; done && "
                            "echo '[sualti_bringup] ALT_HOLD moda aliniyor...' && "
                            "ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "
                            "\"{base_mode: 0, custom_mode: 'ALT_HOLD'}\" && "
                            "sleep 2 && "
                            "echo '[sualti_bringup] Arm ediliyor...' && "
                            "ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "
                            "\"{value: true}\" && "
                            "sleep 2 && "
                            "echo '[sualti_bringup] Son MAVROS state:' && "
                            "ros2 topic echo --once /mavros/state"
                        )
                    ],
                    output="screen"
                )
            ]
        ),
    ])
