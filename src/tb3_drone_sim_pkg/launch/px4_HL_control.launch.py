from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # Namespace ROS del nodo:
    #   namespace:=""
    #       -> /px4_control_node
    #
    #   namespace:="drone1"
    #       -> /drone1/px4_control_node
    namespace = LaunchConfiguration("namespace")
    node_name = LaunchConfiguration("node_name")

    # Parámetros propios del nodo
    drone_ns = LaunchConfiguration("drone_ns")
    odom_topic = LaunchConfiguration("odom_topic")
    marker_frame = LaunchConfiguration("marker_frame")
    target_system = LaunchConfiguration("target_system")

    kp_x = LaunchConfiguration("kp_x")
    ki_x = LaunchConfiguration("ki_x")
    kd_x = LaunchConfiguration("kd_x")

    kp_y = LaunchConfiguration("kp_y")
    ki_y = LaunchConfiguration("ki_y")
    kd_y = LaunchConfiguration("kd_y")

    kp_z = LaunchConfiguration("kp_z")
    ki_z = LaunchConfiguration("ki_z")
    kd_z = LaunchConfiguration("kd_z")

    max_vx = LaunchConfiguration("max_vx")
    max_vy = LaunchConfiguration("max_vy")
    max_vz = LaunchConfiguration("max_vz")
    max_speed_xy = LaunchConfiguration("max_speed_xy")

    integral_limit_x = LaunchConfiguration("integral_limit_x")
    integral_limit_y = LaunchConfiguration("integral_limit_y")
    integral_limit_z = LaunchConfiguration("integral_limit_z")

    control_period_ms = LaunchConfiguration("control_period_ms")
    takeoff_tolerance_xy = LaunchConfiguration("takeoff_tolerance_xy")
    takeoff_tolerance_z = LaunchConfiguration("takeoff_tolerance_z")

    return LaunchDescription([

        # ------------------------------------------------------------
        # Argumentos ROS del nodo
        # ------------------------------------------------------------
        DeclareLaunchArgument(
            "namespace",
            default_value="",
            description="Namespace ROS del nodo. Si está vacío, el nodo será /px4_control_node."
        ),

        DeclareLaunchArgument(
            "node_name",
            default_value="px4_control_node",
            description="Nombre ROS del nodo."
        ),

        # ------------------------------------------------------------
        # Argumentos que corresponden a parámetros del nodo
        # ------------------------------------------------------------
        DeclareLaunchArgument(
            "drone_ns",
            default_value="",
            description="Namespace interno usado por el nodo para prefijar tópicos PX4, servicios y actions."
        ),

        DeclareLaunchArgument(
            "odom_topic",
            default_value="odom",
            description="Nombre del tópico de odometría relativo al namespace interno drone_ns."
        ),

        DeclareLaunchArgument(
            "marker_frame",
            default_value="odom",
            description="Frame usado para publicar los markers de misión."
        ),

        DeclareLaunchArgument(
            "target_system",
            default_value="1",
            description="PX4 MAVLink target_system."
        ),

        DeclareLaunchArgument("kp_x", default_value="0.9"),
        DeclareLaunchArgument("ki_x", default_value="0.0"),
        DeclareLaunchArgument("kd_x", default_value="0.15"),

        DeclareLaunchArgument("kp_y", default_value="0.9"),
        DeclareLaunchArgument("ki_y", default_value="0.0"),
        DeclareLaunchArgument("kd_y", default_value="0.15"),

        DeclareLaunchArgument("kp_z", default_value="0.8"),
        DeclareLaunchArgument("ki_z", default_value="0.0"),
        DeclareLaunchArgument("kd_z", default_value="0.10"),

        DeclareLaunchArgument("max_vx", default_value="1.5"),
        DeclareLaunchArgument("max_vy", default_value="1.5"),
        DeclareLaunchArgument("max_vz", default_value="0.8"),
        DeclareLaunchArgument("max_speed_xy", default_value="1.8"),

        DeclareLaunchArgument("integral_limit_x", default_value="2.0"),
        DeclareLaunchArgument("integral_limit_y", default_value="2.0"),
        DeclareLaunchArgument("integral_limit_z", default_value="2.0"),

        DeclareLaunchArgument("control_period_ms", default_value="50.0"),
        DeclareLaunchArgument("takeoff_tolerance_xy", default_value="0.30"),
        DeclareLaunchArgument("takeoff_tolerance_z", default_value="0.20"),

        # ------------------------------------------------------------
        # Nodo
        # ------------------------------------------------------------
        Node(
            package="me_drone_pkg",
            executable="px4_control_node",
            namespace=namespace,
            name=node_name,
            output="screen",
            emulate_tty=True,
            parameters=[
                {
                    "drone_ns": drone_ns,
                    "odom_topic": odom_topic,
                    "marker_frame": marker_frame,
                    "target_system": target_system,

                    "kp_x": kp_x,
                    "ki_x": ki_x,
                    "kd_x": kd_x,

                    "kp_y": kp_y,
                    "ki_y": ki_y,
                    "kd_y": kd_y,

                    "kp_z": kp_z,
                    "ki_z": ki_z,
                    "kd_z": kd_z,

                    "max_vx": max_vx,
                    "max_vy": max_vy,
                    "max_vz": max_vz,
                    "max_speed_xy": max_speed_xy,

                    "integral_limit_x": integral_limit_x,
                    "integral_limit_y": integral_limit_y,
                    "integral_limit_z": integral_limit_z,

                    "control_period_ms": control_period_ms,
                    "takeoff_tolerance_xy": takeoff_tolerance_xy,
                    "takeoff_tolerance_z": takeoff_tolerance_z,
                }
            ],
        ),
    ])