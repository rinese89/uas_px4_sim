from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# =============================================================================
# ARGUMENTOS DISPONIBLES
# =============================================================================
#
#  Topología de flota
#  ------------------
#  num_leaders   — Número de drones LÍDERES con namespace (px4_1, px4_2, …).
#                  Además siempre se lanza el líder master (sin namespace).
#                  Default: 1
#
#  num_followers — Número de drones SEGUIDORES.
#                  Default: 1
#
#  Namespace de seguidores
#  -----------------------
#  follower_ns_prefix — Prefijo del namespace para los seguidores.
#                       El seguidor i recibirá el namespace "<prefix>_<i>".
#                       Default: "follower"   →  follower_1, follower_2, …
#
#  Líder al que siguen
#  -------------------
#  follower_leader_ns — Namespace del drone LÍDER que seguirán todos los
#                       seguidores. "" → líder master (sin namespace).
#                       Default: ""   (siguen al master)
#
#  Formación (offset respecto al líder)
#  -------------------------------------
#  follower_offset_x  — Desfase en X (ENU, metros). Default: 0.5
#  follower_offset_y  — Desfase en Y (ENU, metros). Default: 0.0
#
#  Vuelo
#  -----
#  leader_height   — Altura de vuelo de los líderes (m). Default: 5.0
#  follower_height — Altura de vuelo de los seguidores (m). Default: 5.0
#
#  PID (compartido por todos los seguidores)
#  -----------------------------------------
#  follower_kp_x / follower_ki_x / follower_kd_x
#  follower_kp_y / follower_ki_y / follower_kd_y
#  follower_kp_z / follower_ki_z / follower_kd_z
#
#  Saturaciones (seguidores)
#  -------------------------
#  follower_max_vx / follower_max_vy / follower_max_vz / follower_max_speed_xy
#
#  Tolerancias (seguidores)
#  ------------------------
#  follower_goal_tolerance / follower_slowdown_radius
#
# =============================================================================


def generate_all_nodes(context):

    def get(name):
        return LaunchConfiguration(name).perform(context)

    # ── Topología ─────────────────────────────────────────────────────────────
    num_leaders   = int(get('num_leaders'))
    num_followers = int(get('num_followers'))

    # ── Seguidores ────────────────────────────────────────────────────────────
    follower_ns_prefix  = get('follower_ns_prefix')
    follower_leader_ns  = get('follower_leader_ns')
    follower_offset_x   = float(get('follower_offset_x'))
    follower_offset_y   = float(get('follower_offset_y'))
    follower_height     = float(get('follower_height'))

    follower_kp_x = float(get('follower_kp_x'))
    follower_ki_x = float(get('follower_ki_x'))
    follower_kd_x = float(get('follower_kd_x'))
    follower_kp_y = float(get('follower_kp_y'))
    follower_ki_y = float(get('follower_ki_y'))
    follower_kd_y = float(get('follower_kd_y'))
    follower_kp_z = float(get('follower_kp_z'))
    follower_ki_z = float(get('follower_ki_z'))
    follower_kd_z = float(get('follower_kd_z'))

    follower_max_vx       = float(get('follower_max_vx'))
    follower_max_vy       = float(get('follower_max_vy'))
    follower_max_vz       = float(get('follower_max_vz'))
    follower_max_speed_xy = float(get('follower_max_speed_xy'))

    follower_goal_tolerance  = float(get('follower_goal_tolerance'))
    follower_slowdown_radius = float(get('follower_slowdown_radius'))

    # ── Líderes ───────────────────────────────────────────────────────────────
    leader_height = float(get('leader_height'))

    nodes = []

    # =========================================================================
    # LÍDERES
    # =========================================================================

    # ── Master (sin namespace) ────────────────────────────────────────────────
    nodes.append(
        Node(
            package='me_drone_pkg',
            executable='mision_node',
            name='mision_node_master',
            output='screen',
            parameters=[{
                'drone_ns':     '',
                'height':       leader_height,
                'use_sim_time': True,
            }]
        )
    )

    # ── Líderes con namespace px4_1 … px4_N ──────────────────────────────────
    for i in range(1, num_leaders + 1):
        drone_ns = f'px4_{i}'
        nodes.append(
            Node(
                package='me_drone_pkg',
                executable='mision_node',
                name=f'mision_node_leader_{i}',
                output='screen',
                parameters=[{
                    'drone_ns':     drone_ns,
                    'height':       leader_height,
                    'use_sim_time': True,
                }]
            )
        )

    # =========================================================================
    # SEGUIDORES
    # =========================================================================
    #
    # Cada seguidor i recibe:
    #   drone_ns  → "<follower_ns_prefix>_<i>"   (su propio namespace PX4)
    #   leader_ns → follower_leader_ns            (a quién siguen)
    #   offset_x/y y el resto de parámetros PID/vuelo configurados globalmente.
    #
    # Si se necesitan offsets distintos por seguidor, la función se puede
    # ampliar con una lista de offsets; por ahora todos usan el mismo.
    # =========================================================================
    for i in range(1, num_followers + 1):
        follower_ns = f'{follower_ns_prefix}_{i}'
        nodes.append(
            Node(
                package='me_drone_pkg',
                executable='mision_follower_node',
                name=f'mision_follower_node_{i}',
                output='screen',
                parameters=[{
                    # Identidad del seguidor
                    'drone_ns':     follower_ns,
                    # Líder a seguir
                    'leader_ns':    follower_leader_ns,
                    # Formación
                    'offset_x':     follower_offset_x,
                    'offset_y':     follower_offset_y,
                    # Vuelo
                    'height':       follower_height,
                    # PID X
                    'kp_x': follower_kp_x,
                    'ki_x': follower_ki_x,
                    'kd_x': follower_kd_x,
                    # PID Y
                    'kp_y': follower_kp_y,
                    'ki_y': follower_ki_y,
                    'kd_y': follower_kd_y,
                    # PID Z
                    'kp_z': follower_kp_z,
                    'ki_z': follower_ki_z,
                    'kd_z': follower_kd_z,
                    # Saturaciones
                    'max_vx':       follower_max_vx,
                    'max_vy':       follower_max_vy,
                    'max_vz':       follower_max_vz,
                    'max_speed_xy': follower_max_speed_xy,
                    # Tolerancias
                    'goal_tolerance':  follower_goal_tolerance,
                    'slowdown_radius': follower_slowdown_radius,
                    # Sim
                    'use_sim_time': True,
                }]
            )
        )

    return nodes


def generate_launch_description():

    # =========================================================================
    # DECLARACIÓN DE ARGUMENTOS
    # =========================================================================

    args = [

        # ── Topología ─────────────────────────────────────────────────────────
        DeclareLaunchArgument(
            'num_leaders',
            default_value='1',
            description=(
                'Nº de drones LÍDERES con namespace (px4_1 … px4_N). '
                'El master (sin namespace) se lanza siempre.'
            )
        ),
        DeclareLaunchArgument(
            'num_followers',
            default_value='1',
            description='Nº de drones SEGUIDORES a lanzar.'
        ),

        # ── Seguidores: identidad ─────────────────────────────────────────────
        DeclareLaunchArgument(
            'follower_ns_prefix',
            default_value='follower',
            description=(
                'Prefijo del namespace para los seguidores. '
                'El seguidor i usará "<prefix>_<i>" (ej. follower_1).'
            )
        ),
        DeclareLaunchArgument(
            'follower_leader_ns',
            default_value='',
            description=(
                'Namespace del drone LÍDER al que seguirán todos los seguidores. '
                'Vacío ("") → líder master (sin namespace). '
                'Ej: "px4_1" para seguir al primer líder con namespace.'
            )
        ),

        # ── Seguidores: formación ─────────────────────────────────────────────
        DeclareLaunchArgument(
            'follower_offset_x',
            default_value='0.5',
            description='Desfase X (ENU, metros) respecto al líder. Default 0.5 m.'
        ),
        DeclareLaunchArgument(
            'follower_offset_y',
            default_value='0.0',
            description='Desfase Y (ENU, metros) respecto al líder. Default 0.0 m.'
        ),

        # ── Vuelo ─────────────────────────────────────────────────────────────
        DeclareLaunchArgument(
            'leader_height',
            default_value='5.0',
            description='Altura de vuelo de todos los líderes (m).'
        ),
        DeclareLaunchArgument(
            'follower_height',
            default_value='5.0',
            description='Altura de vuelo de todos los seguidores (m).'
        ),

        # ── Seguidores: PID X ─────────────────────────────────────────────────
        DeclareLaunchArgument('follower_kp_x', default_value='0.9',  description='PID seguidor — Kp eje X.'),
        DeclareLaunchArgument('follower_ki_x', default_value='0.0',  description='PID seguidor — Ki eje X.'),
        DeclareLaunchArgument('follower_kd_x', default_value='0.15', description='PID seguidor — Kd eje X.'),

        # ── Seguidores: PID Y ─────────────────────────────────────────────────
        DeclareLaunchArgument('follower_kp_y', default_value='0.9',  description='PID seguidor — Kp eje Y.'),
        DeclareLaunchArgument('follower_ki_y', default_value='0.0',  description='PID seguidor — Ki eje Y.'),
        DeclareLaunchArgument('follower_kd_y', default_value='0.15', description='PID seguidor — Kd eje Y.'),

        # ── Seguidores: PID Z ─────────────────────────────────────────────────
        DeclareLaunchArgument('follower_kp_z', default_value='0.8',  description='PID seguidor — Kp eje Z.'),
        DeclareLaunchArgument('follower_ki_z', default_value='0.0',  description='PID seguidor — Ki eje Z.'),
        DeclareLaunchArgument('follower_kd_z', default_value='0.10', description='PID seguidor — Kd eje Z.'),

        # ── Seguidores: saturaciones ──────────────────────────────────────────
        DeclareLaunchArgument('follower_max_vx',       default_value='1.5', description='Vel. máx. eje X del seguidor (m/s).'),
        DeclareLaunchArgument('follower_max_vy',       default_value='1.5', description='Vel. máx. eje Y del seguidor (m/s).'),
        DeclareLaunchArgument('follower_max_vz',       default_value='0.8', description='Vel. máx. eje Z del seguidor (m/s).'),
        DeclareLaunchArgument('follower_max_speed_xy', default_value='1.8', description='Vel. máx. módulo XY del seguidor (m/s).'),

        # ── Seguidores: tolerancias ───────────────────────────────────────────
        DeclareLaunchArgument('follower_goal_tolerance',  default_value='0.30', description='Tolerancia de posición del seguidor (m).'),
        DeclareLaunchArgument('follower_slowdown_radius', default_value='1.5',  description='Radio de deceleración del seguidor (m).'),
    ]

    # =========================================================================
    # FUNCIÓN GENERADORA + RETARDO
    # =========================================================================
    all_nodes = OpaqueFunction(function=generate_all_nodes)

    delayed_nodes = TimerAction(
        period=4.0,
        actions=[all_nodes]
    )

    return LaunchDescription(args + [delayed_nodes])
