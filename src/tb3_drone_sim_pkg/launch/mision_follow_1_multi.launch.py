from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # =========================
    # Argumentos generales
    # =========================
    launch_delay_arg = DeclareLaunchArgument(
        'launch_delay',
        default_value='4.0',
        description='Retardo en segundos antes de lanzar los nodos de mision'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Usar el reloj de simulacion'
    )

    # =========================
    # Argumentos del drone lider
    # =========================
    leader_drone_ns_arg = DeclareLaunchArgument(
        'leader_drone_ns',
        default_value='',
        description='Namespace del drone lider. Si esta vacio, el lider no usa namespace'
    )

    leader_node_name_arg = DeclareLaunchArgument(
        'leader_node_name',
        default_value='mision_node_leader',
        description='Nombre del nodo ROS2 del drone lider'
    )

    # =========================
    # Argumentos del drone seguidor
    # =========================
    follower_drone_ns_arg = DeclareLaunchArgument(
        'follower_drone_ns',
        default_value='px4_1',
        description='Namespace del drone seguidor'
    )

    follower_node_name_arg = DeclareLaunchArgument(
        'follower_node_name',
        default_value='mision_node_follower',
        description='Nombre del nodo ROS2 del drone seguidor'
    )

    follower_odom_topic_arg = DeclareLaunchArgument(
        'follower_odom_topic',
        default_value='odom',
        description='Topico de odometria propia del seguidor, relativo a follower_drone_ns si no empieza por /'
    )

    follower_leader_odom_base_topic_arg = DeclareLaunchArgument(
        'follower_leader_odom_base_topic',
        default_value='/fmu/out/vehicle_odometry',
        description='Topico base PX4 de odometria del lider. Se antepone leader_drone_ns si no esta vacio'
    )

    follower_marker_frame_arg = DeclareLaunchArgument(
        'follower_marker_frame',
        default_value='map',
        description='Frame usado por los marcadores de visualizacion del seguidor'
    )

    follower_follow_margin_arg = DeclareLaunchArgument(
        'follower_follow_margin',
        default_value='0.5',
        description='Margen de seguimiento en metros respecto a la referencia del lider'
    )

    follower_leader_offset_x_arg = DeclareLaunchArgument(
        'follower_leader_offset_x',
        default_value='0.0',
        description='Offset X ENU aplicado a la posicion del lider para generar la referencia del seguidor'
    )

    follower_leader_offset_y_arg = DeclareLaunchArgument(
        'follower_leader_offset_y',
        default_value='0.0',
        description='Offset Y ENU aplicado a la posicion del lider para generar la referencia del seguidor'
    )

    follower_leader_offset_z_arg = DeclareLaunchArgument(
        'follower_leader_offset_z',
        default_value='0.0',
        description='Offset Z ENU aplicado a la posicion del lider para generar la referencia del seguidor'
    )

    follower_kp_x_arg = DeclareLaunchArgument(
        'follower_kp_x',
        default_value='0.9',
        description='Ganancia proporcional X del controlador PID del seguidor'
    )

    follower_ki_x_arg = DeclareLaunchArgument(
        'follower_ki_x',
        default_value='0.0',
        description='Ganancia integral X del controlador PID del seguidor'
    )

    follower_kd_x_arg = DeclareLaunchArgument(
        'follower_kd_x',
        default_value='0.15',
        description='Ganancia derivativa X del controlador PID del seguidor'
    )

    follower_kp_y_arg = DeclareLaunchArgument(
        'follower_kp_y',
        default_value='0.9',
        description='Ganancia proporcional Y del controlador PID del seguidor'
    )

    follower_ki_y_arg = DeclareLaunchArgument(
        'follower_ki_y',
        default_value='0.0',
        description='Ganancia integral Y del controlador PID del seguidor'
    )

    follower_kd_y_arg = DeclareLaunchArgument(
        'follower_kd_y',
        default_value='0.15',
        description='Ganancia derivativa Y del controlador PID del seguidor'
    )

    follower_kp_z_arg = DeclareLaunchArgument(
        'follower_kp_z',
        default_value='0.8',
        description='Ganancia proporcional Z del controlador PID del seguidor'
    )

    follower_ki_z_arg = DeclareLaunchArgument(
        'follower_ki_z',
        default_value='0.0',
        description='Ganancia integral Z del controlador PID del seguidor'
    )

    follower_kd_z_arg = DeclareLaunchArgument(
        'follower_kd_z',
        default_value='0.10',
        description='Ganancia derivativa Z del controlador PID del seguidor'
    )

    follower_max_vx_arg = DeclareLaunchArgument(
        'follower_max_vx',
        default_value='1.5',
        description='Velocidad maxima X ENU del seguidor en m/s'
    )

    follower_max_vy_arg = DeclareLaunchArgument(
        'follower_max_vy',
        default_value='1.5',
        description='Velocidad maxima Y ENU del seguidor en m/s'
    )

    follower_max_vz_arg = DeclareLaunchArgument(
        'follower_max_vz',
        default_value='0.8',
        description='Velocidad maxima Z ENU del seguidor en m/s'
    )

    follower_max_speed_xy_arg = DeclareLaunchArgument(
        'follower_max_speed_xy',
        default_value='1.8',
        description='Modulo maximo de velocidad horizontal XY del seguidor en m/s'
    )

    follower_integral_limit_x_arg = DeclareLaunchArgument(
        'follower_integral_limit_x',
        default_value='2.0',
        description='Limite del termino integral X del seguidor'
    )

    follower_integral_limit_y_arg = DeclareLaunchArgument(
        'follower_integral_limit_y',
        default_value='2.0',
        description='Limite del termino integral Y del seguidor'
    )

    follower_integral_limit_z_arg = DeclareLaunchArgument(
        'follower_integral_limit_z',
        default_value='2.0',
        description='Limite del termino integral Z del seguidor'
    )

    follower_control_period_ms_arg = DeclareLaunchArgument(
        'follower_control_period_ms',
        default_value='50.0',
        description='Periodo de control del seguidor en milisegundos'
    )

    # =========================
    # Nodo lider
    # =========================
    leader_node = Node(
        package='me_drone_pkg',
        executable='mision_node',
        name=LaunchConfiguration('leader_node_name'),
        output='screen',
        parameters=[{
            'drone_ns': LaunchConfiguration('leader_drone_ns'),
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )

    # =========================
    # Nodo seguidor
    # =========================
    follower_node = Node(
        package='me_drone_pkg',
        executable='mision_follower_1_node',
        name=LaunchConfiguration('follower_node_name'),
        output='screen',
        parameters=[{
            'drone_ns': LaunchConfiguration('follower_drone_ns'),
            'odom_topic': LaunchConfiguration('follower_odom_topic'),

            # El seguidor usa este namespace para construir:
            # /<leader_drone_ns>/fmu/out/vehicle_odometry
            # Si leader_drone_ns esta vacio, se suscribe a /fmu/out/vehicle_odometry.
            'leader_drone_ns': LaunchConfiguration('leader_drone_ns'),
            'leader_odom_base_topic': LaunchConfiguration('follower_leader_odom_base_topic'),

            'marker_frame': LaunchConfiguration('follower_marker_frame'),
            'follow_margin': LaunchConfiguration('follower_follow_margin'),

            'leader_offset_x': LaunchConfiguration('follower_leader_offset_x'),
            'leader_offset_y': LaunchConfiguration('follower_leader_offset_y'),
            'leader_offset_z': LaunchConfiguration('follower_leader_offset_z'),

            'kp_x': LaunchConfiguration('follower_kp_x'),
            'ki_x': LaunchConfiguration('follower_ki_x'),
            'kd_x': LaunchConfiguration('follower_kd_x'),

            'kp_y': LaunchConfiguration('follower_kp_y'),
            'ki_y': LaunchConfiguration('follower_ki_y'),
            'kd_y': LaunchConfiguration('follower_kd_y'),

            'kp_z': LaunchConfiguration('follower_kp_z'),
            'ki_z': LaunchConfiguration('follower_ki_z'),
            'kd_z': LaunchConfiguration('follower_kd_z'),

            'max_vx': LaunchConfiguration('follower_max_vx'),
            'max_vy': LaunchConfiguration('follower_max_vy'),
            'max_vz': LaunchConfiguration('follower_max_vz'),
            'max_speed_xy': LaunchConfiguration('follower_max_speed_xy'),

            'integral_limit_x': LaunchConfiguration('follower_integral_limit_x'),
            'integral_limit_y': LaunchConfiguration('follower_integral_limit_y'),
            'integral_limit_z': LaunchConfiguration('follower_integral_limit_z'),

            'control_period_ms': LaunchConfiguration('follower_control_period_ms'),
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )

    delayed_mission = TimerAction(
        period=LaunchConfiguration('launch_delay'),
        actions=[leader_node, follower_node]
    )

    return LaunchDescription([
        launch_delay_arg,
        use_sim_time_arg,

        leader_drone_ns_arg,
        leader_node_name_arg,

        follower_drone_ns_arg,
        follower_node_name_arg,
        follower_odom_topic_arg,
        follower_leader_odom_base_topic_arg,
        follower_marker_frame_arg,
        follower_follow_margin_arg,
        follower_leader_offset_x_arg,
        follower_leader_offset_y_arg,
        follower_leader_offset_z_arg,

        follower_kp_x_arg,
        follower_ki_x_arg,
        follower_kd_x_arg,
        follower_kp_y_arg,
        follower_ki_y_arg,
        follower_kd_y_arg,
        follower_kp_z_arg,
        follower_ki_z_arg,
        follower_kd_z_arg,

        follower_max_vx_arg,
        follower_max_vy_arg,
        follower_max_vz_arg,
        follower_max_speed_xy_arg,
        follower_integral_limit_x_arg,
        follower_integral_limit_y_arg,
        follower_integral_limit_z_arg,
        follower_control_period_ms_arg,

        delayed_mission
    ])
