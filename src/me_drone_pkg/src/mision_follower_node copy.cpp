// =============================================================================
// follower_node.cpp
// Nodo ROS2 Humble — Drone Seguidor PX4 + Gazebo SITL
//
// Suscripción al tópico vehicle_odometry del drone líder para obtener su
// posición y seguirla con un margen configurable en XY.
//
// Parámetros externos:
//   drone_ns       (string, default "")   — namespace del drone SEGUIDOR
//   leader_ns      (string, default "")   — namespace del drone LÍDER
//                                           Si está vacío el tópico de odometría
//                                           del líder no lleva prefijo.
//   odom_topic     (string, default "odom") — tópico de odometría propio (nav_msgs)
//   marker_frame   (string, default "map")
//   height         (double, default 5.0)  — altura de vuelo en metros
//   offset_x       (double, default 0.5)  — desfase X respecto al líder (ENU)
//   offset_y       (double, default 0.0)  — desfase Y respecto al líder (ENU)
//   goal_tolerance (double, default 0.30)
//   slowdown_radius(double, default 1.5)
//   kp_x/ki_x/kd_x, kp_y/ki_y/kd_y, kp_z/ki_z/kd_z
//   max_vx/max_vy/max_vz/max_speed_xy
//   integral_limit_x/y/z
//   control_period_ms (double, default 50.0)
// =============================================================================

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>

#include <std_srvs/srv/trigger.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <array>
#include <string>
#include <cmath>
#include <limits>
#include <algorithm>
#include <functional>

using namespace std::chrono_literals;

// =============================================================================
// CONVERSIÓN DE MARCO: vehicle_odometry usa NED (PX4), el control trabaja en ENU
// =============================================================================
//
// vehicle_odometry.position → NED: [Norte, Este, -Altura]
// Para convertir a ENU:
//   ENU_x =  NED_y
//   ENU_y =  NED_x
//   ENU_z = -NED_z
//
// Así tanto la posición del líder como la del seguidor viven en el mismo
// espacio ENU en el que se calcula el PID.

class DroneFollowerNode : public rclcpp::Node
{
public:
    DroneFollowerNode() : Node("drone_follower_node")
    {
        // =====================================================================
        // DECLARACIÓN DE PARÁMETROS
        // =====================================================================

        // Namespace propio y tópicos
        this->declare_parameter<std::string>("drone_ns",     "");
        this->declare_parameter<std::string>("leader_ns",    "");
        this->declare_parameter<std::string>("odom_topic",   "odom");
        this->declare_parameter<std::string>("marker_frame", "map");

        // Vuelo
        this->declare_parameter<double>("height", 5.0);

        // Margen/offset respecto al líder (en ENU, metros)
        this->declare_parameter<double>("offset_x",  0.5);
        this->declare_parameter<double>("offset_y",  0.0);

        // Tolerancias
        this->declare_parameter<double>("goal_tolerance",  0.30);
        this->declare_parameter<double>("slowdown_radius", 1.5);

        // PID XY
        this->declare_parameter<double>("kp_x", 0.9);
        this->declare_parameter<double>("ki_x", 0.0);
        this->declare_parameter<double>("kd_x", 0.15);

        this->declare_parameter<double>("kp_y", 0.9);
        this->declare_parameter<double>("ki_y", 0.0);
        this->declare_parameter<double>("kd_y", 0.15);

        // PID Z
        this->declare_parameter<double>("kp_z", 0.8);
        this->declare_parameter<double>("ki_z", 0.0);
        this->declare_parameter<double>("kd_z", 0.10);

        // Saturaciones
        this->declare_parameter<double>("max_vx",       1.5);
        this->declare_parameter<double>("max_vy",       1.5);
        this->declare_parameter<double>("max_vz",       0.8);
        this->declare_parameter<double>("max_speed_xy", 1.8);

        // Anti-windup
        this->declare_parameter<double>("integral_limit_x", 2.0);
        this->declare_parameter<double>("integral_limit_y", 2.0);
        this->declare_parameter<double>("integral_limit_z", 2.0);

        // Frecuencia de control
        this->declare_parameter<double>("control_period_ms", 50.0);

        // =====================================================================
        // LECTURA DE PARÁMETROS
        // =====================================================================
        this->get_parameter("drone_ns",     drone_ns_);
        this->get_parameter("leader_ns",    leader_ns_);
        this->get_parameter("odom_topic",   odom_topic_);
        this->get_parameter("marker_frame", marker_frame_);

        this->get_parameter("height",   height_);
        this->get_parameter("offset_x", offset_x_);
        this->get_parameter("offset_y", offset_y_);

        this->get_parameter("goal_tolerance",  goal_tolerance_);
        this->get_parameter("slowdown_radius", slowdown_radius_);

        this->get_parameter("kp_x", kp_x_); this->get_parameter("ki_x", ki_x_); this->get_parameter("kd_x", kd_x_);
        this->get_parameter("kp_y", kp_y_); this->get_parameter("ki_y", ki_y_); this->get_parameter("kd_y", kd_y_);
        this->get_parameter("kp_z", kp_z_); this->get_parameter("ki_z", ki_z_); this->get_parameter("kd_z", kd_z_);

        this->get_parameter("max_vx",       max_vx_);
        this->get_parameter("max_vy",       max_vy_);
        this->get_parameter("max_vz",       max_vz_);
        this->get_parameter("max_speed_xy", max_speed_xy_);

        this->get_parameter("integral_limit_x", integral_limit_x_);
        this->get_parameter("integral_limit_y", integral_limit_y_);
        this->get_parameter("integral_limit_z", integral_limit_z_);

        this->get_parameter("control_period_ms", control_period_ms_);

        // Prefijos de namespace
        ns_prefix_     = drone_ns_.empty()  ? "" : "/" + drone_ns_;
        leader_prefix_ = leader_ns_.empty() ? "" : "/" + leader_ns_;

        // =====================================================================
        // TÓPICO DE ODOMETRÍA DEL LÍDER
        //
        // Base:    /fmu/out/vehicle_odometry
        // Con ns:  /<leader_ns>/fmu/out/vehicle_odometry
        // =====================================================================
        const std::string leader_odom_topic =
            leader_prefix_ + "/fmu/out/vehicle_odometry";

        RCLCPP_INFO(this->get_logger(),
                    "[follower] Suscribiéndose al tópico del líder: '%s'",
                    leader_odom_topic.c_str());

        // =====================================================================
        // COMUNICACIONES
        // =====================================================================

        // Servicio de control (en el namespace del seguidor)
        control_client_ = this->create_client<std_srvs::srv::Trigger>(
            ns_prefix_ + "/enable_control");

        // Publicadores PX4 (en el namespace del seguidor)
        ocm_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
            ns_prefix_ + "/fmu/in/offboard_control_mode", 10);

        setpoint_pub_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            ns_prefix_ + "/fmu/in/trajectory_setpoint", 10);

        // Visualización en RViz2
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            ns_prefix_ + "/follower_markers", 10);

        // Odometría propia (nav_msgs — para el PID del seguidor)
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            ns_prefix_ + "/" + odom_topic_,
            10,
            std::bind(&DroneFollowerNode::odom_callback, this, std::placeholders::_1));

        // Odometría del líder (px4_msgs::VehicleOdometry — NED)
        leader_odom_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            leader_odom_topic,
            rclcpp::QoS(10).best_effort(),   // PX4 usa best_effort
            std::bind(&DroneFollowerNode::leader_odom_callback, this, std::placeholders::_1));

        // Timer de control
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(control_period_ms_)),
            std::bind(&DroneFollowerNode::tick, this));

        RCLCPP_INFO(this->get_logger(),
                    "[follower] Nodo iniciado. drone_ns='%s' | leader_ns='%s' | "
                    "offset=(%.2f, %.2f) m | height=%.2f m",
                    drone_ns_.c_str(), leader_ns_.c_str(),
                    offset_x_, offset_y_, height_);
    }

private:
    // =========================================================================
    // UTILIDADES
    // =========================================================================
    uint64_t now_us() const
    {
        return this->now().nanoseconds() / 1000;
    }

    static double clamp(double v, double lo, double hi)
    {
        return std::max(lo, std::min(v, hi));
    }

    static double norm2d(double x, double y)
    {
        return std::sqrt(x * x + y * y);
    }

    static geometry_msgs::msg::Point make_point(double x, double y, double z = 0.0)
    {
        geometry_msgs::msg::Point p;
        p.x = x; p.y = y; p.z = z;
        return p;
    }

    static double nan_f64()
    {
        return std::numeric_limits<double>::quiet_NaN();
    }

    // =========================================================================
    // CALLBACKS
    // =========================================================================

    // Odometría propia — nav_msgs (ENU)
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
        current_z_ = msg->pose.pose.position.z;
        has_own_odom_ = true;
    }

    // Odometría del líder — px4_msgs VehicleOdometry (NED → convertir a ENU)
    void leader_odom_callback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
    {
        // vehicle_odometry.position = [NED_x, NED_y, NED_z]
        // Conversión NED → ENU:
        //   ENU_x =  NED_y
        //   ENU_y =  NED_x
        //   ENU_z = -NED_z
        leader_x_enu_ =  static_cast<double>(msg->position[1]);
        leader_y_enu_ =  static_cast<double>(msg->position[0]);
        leader_z_enu_ = -static_cast<double>(msg->position[2]);
        has_leader_odom_ = true;
    }

    // =========================================================================
    // OBJETIVO: posición del líder + offset
    // =========================================================================
    // El seguidor apunta a:
    //   goal_x = leader_x + offset_x
    //   goal_y = leader_y + offset_y
    //
    // El offset permite mantener formación sin colisionar con el líder.
    // Por defecto: 0.5 m en X (detrás o al lado según orientación de misión).
    std::array<double, 2> compute_goal() const
    {
        return {leader_x_enu_ + offset_x_, leader_y_enu_ + offset_y_};
    }

    // =========================================================================
    // CONTROL EXTERNO
    // =========================================================================
    void request_control()
    {
        if (control_requested_) return;

        if (!control_client_->wait_for_service(1s)) {
            RCLCPP_WARN(this->get_logger(),
                        "[follower][%s] Servicio enable_control no disponible",
                        drone_ns_.c_str());
            return;
        }

        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        control_client_->async_send_request(
            req,
            [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future)
            {
                try {
                    auto res = future.get();
                    if (res->success) {
                        control_granted_ = true;
                        RCLCPP_INFO(this->get_logger(),
                                    "[follower][%s] Control concedido",
                                    drone_ns_.c_str());
                    } else {
                        RCLCPP_WARN(this->get_logger(),
                                    "[follower][%s] Control denegado: %s",
                                    drone_ns_.c_str(), res->message.c_str());
                    }
                } catch (const std::exception & e) {
                    RCLCPP_ERROR(this->get_logger(),
                                 "[follower][%s] Error en servicio: %s",
                                 drone_ns_.c_str(), e.what());
                }
            });

        control_requested_ = true;
    }

    // =========================================================================
    // PUBLICACIÓN PX4
    // =========================================================================
    void publish_offboard_control_mode(uint64_t ts)
    {
        px4_msgs::msg::OffboardControlMode msg{};
        msg.timestamp    = ts;
        msg.position     = false;
        msg.velocity     = true;
        msg.acceleration = false;
        msg.attitude     = false;
        msg.body_rate    = false;
        ocm_pub_->publish(msg);
    }

    // Conversión ENU → NED para el setpoint de velocidad
    //   NED_x =  ENU_y   (Norte ← Y_ENU)
    //   NED_y =  ENU_x   (Este  ← X_ENU)
    //   NED_z = -ENU_z   (Down  ← -Up)
    void publish_velocity_setpoint(uint64_t ts,
                                   double vx_enu,
                                   double vy_enu,
                                   double vz_enu)
    {
        px4_msgs::msg::TrajectorySetpoint sp{};
        sp.timestamp = ts;

        sp.position = {
            static_cast<float>(nan_f64()),
            static_cast<float>(nan_f64()),
            static_cast<float>(nan_f64())
        };

        sp.velocity = {
            static_cast<float>( vy_enu),   // NED X ←  ENU Y
            static_cast<float>( vx_enu),   // NED Y ←  ENU X
            static_cast<float>(-vz_enu)    // NED Z ← -ENU Z
        };

        sp.acceleration = {
            static_cast<float>(nan_f64()),
            static_cast<float>(nan_f64()),
            static_cast<float>(nan_f64())
        };

        sp.yaw      = static_cast<float>(nan_f64());
        sp.yawspeed = 0.0f;

        setpoint_pub_->publish(sp);
    }

    // =========================================================================
    // RESET PID
    // =========================================================================
    void reset_pid_state()
    {
        ix_ = iy_ = iz_ = 0.0;
        prev_ex_ = prev_ey_ = prev_ez_ = 0.0;
        pid_initialized_       = false;
        first_derivative_tick_ = true;
        last_control_time_     = this->now().seconds();
    }

    // =========================================================================
    // CÁLCULO Y PUBLICACIÓN DEL CONTROL
    // =========================================================================
    void compute_and_publish_control(uint64_t ts)
    {
        const auto goal = compute_goal();

        // Errores en ENU
        const double ex = goal[0] - current_x_;
        const double ey = goal[1] - current_y_;
        const double ez = height_  - current_z_;

        const double dist_xy = norm2d(ex, ey);

        // dt
        const double now_s = this->now().seconds();
        double dt = now_s - last_control_time_;
        if (!pid_initialized_) {
            dt = control_period_ms_ / 1000.0;
            pid_initialized_ = true;
        }
        last_control_time_ = now_s;
        if (dt <= 1e-6) dt = control_period_ms_ / 1000.0;

        // Integral con anti-windup
        ix_ += ex * dt;
        iy_ += ey * dt;
        iz_ += ez * dt;
        ix_ = clamp(ix_, -integral_limit_x_, integral_limit_x_);
        iy_ = clamp(iy_, -integral_limit_y_, integral_limit_y_);
        iz_ = clamp(iz_, -integral_limit_z_, integral_limit_z_);

        // Derivada — suprimida en el primer tick tras reset para evitar spike
        double dex = 0.0, dey = 0.0, dez = 0.0;
        if (!first_derivative_tick_) {
            dex = (ex - prev_ex_) / dt;
            dey = (ey - prev_ey_) / dt;
            dez = (ez - prev_ez_) / dt;
        }
        first_derivative_tick_ = false;

        prev_ex_ = ex;
        prev_ey_ = ey;
        prev_ez_ = ez;

        // Salidas PID en ENU
        double vx = kp_x_ * ex + ki_x_ * ix_ + kd_x_ * dex;
        double vy = kp_y_ * ey + ki_y_ * iy_ + kd_y_ * dey;
        double vz = kp_z_ * ez + ki_z_ * iz_ + kd_z_ * dez;

        // Slowdown cerca del objetivo: reducir velocidad máxima permitida en XY
        double effective_max_xy = max_speed_xy_;
        if (dist_xy < slowdown_radius_ && slowdown_radius_ > 1e-6) {
            const double alpha = clamp(dist_xy / slowdown_radius_, 0.15, 1.0);
            effective_max_xy *= alpha;
        }

        // Saturación por eje
        vx = clamp(vx, -max_vx_, max_vx_);
        vy = clamp(vy, -max_vy_, max_vy_);
        vz = clamp(vz, -max_vz_, max_vz_);

        // Saturación del módulo XY
        const double vxy = norm2d(vx, vy);
        if (vxy > effective_max_xy && vxy > 1e-9) {
            const double scale = effective_max_xy / vxy;
            vx *= scale;
            vy *= scale;
        }

        publish_offboard_control_mode(ts);
        publish_velocity_setpoint(ts, vx, vy, vz);

        RCLCPP_DEBUG(this->get_logger(),
            "[follower][%s] leader_enu=(%.2f, %.2f) goal=(%.2f, %.2f) "
            "pos=(%.2f, %.2f) err=(%.2f, %.2f) vel=(%.2f, %.2f)",
            drone_ns_.c_str(),
            leader_x_enu_, leader_y_enu_,
            goal[0], goal[1],
            current_x_, current_y_,
            ex, ey,
            vx, vy);
    }

    // =========================================================================
    // MARKERS RVIZ2
    // =========================================================================
    void publish_markers()
    {
        if (!has_leader_odom_) return;

        visualization_msgs::msg::MarkerArray array;

        // Borrado previo
        {
            visualization_msgs::msg::Marker del;
            del.header.frame_id = marker_frame_;
            del.header.stamp    = this->now();
            del.ns              = "follower";
            del.id              = 0;
            del.action          = visualization_msgs::msg::Marker::DELETEALL;
            array.markers.push_back(del);
        }

        // Esfera en la posición del LÍDER (azul)
        {
            visualization_msgs::msg::Marker leader_mk;
            leader_mk.header.frame_id    = marker_frame_;
            leader_mk.header.stamp       = this->now();
            leader_mk.ns                 = "follower_leader_pos";
            leader_mk.id                 = 1;
            leader_mk.type               = visualization_msgs::msg::Marker::SPHERE;
            leader_mk.action             = visualization_msgs::msg::Marker::ADD;
            leader_mk.pose.position.x    = leader_x_enu_;
            leader_mk.pose.position.y    = leader_y_enu_;
            leader_mk.pose.position.z    = leader_z_enu_;
            leader_mk.pose.orientation.w = 1.0;
            leader_mk.scale.x = leader_mk.scale.y = leader_mk.scale.z = 0.35;
            leader_mk.color.r = 0.1f;
            leader_mk.color.g = 0.4f;
            leader_mk.color.b = 1.0f;
            leader_mk.color.a = 0.8f;
            array.markers.push_back(leader_mk);
        }

        // Esfera en el objetivo del seguidor (líder + offset) (naranja)
        {
            const auto goal = compute_goal();
            visualization_msgs::msg::Marker goal_mk;
            goal_mk.header.frame_id    = marker_frame_;
            goal_mk.header.stamp       = this->now();
            goal_mk.ns                 = "follower_goal";
            goal_mk.id                 = 2;
            goal_mk.type               = visualization_msgs::msg::Marker::SPHERE;
            goal_mk.action             = visualization_msgs::msg::Marker::ADD;
            goal_mk.pose.position.x    = goal[0];
            goal_mk.pose.position.y    = goal[1];
            goal_mk.pose.position.z    = height_;
            goal_mk.pose.orientation.w = 1.0;
            goal_mk.scale.x = goal_mk.scale.y = goal_mk.scale.z = 0.30;
            goal_mk.color.r = 1.0f;
            goal_mk.color.g = 0.55f;
            goal_mk.color.b = 0.0f;
            goal_mk.color.a = 1.0f;
            array.markers.push_back(goal_mk);
        }

        // Línea líder → objetivo del seguidor (muestra el offset)
        {
            const auto goal = compute_goal();
            visualization_msgs::msg::Marker line;
            line.header.frame_id    = marker_frame_;
            line.header.stamp       = this->now();
            line.ns                 = "follower_offset_line";
            line.id                 = 3;
            line.type               = visualization_msgs::msg::Marker::LINE_STRIP;
            line.action             = visualization_msgs::msg::Marker::ADD;
            line.pose.orientation.w = 1.0;
            line.scale.x            = 0.04;
            line.color.r            = 1.0f;
            line.color.g            = 1.0f;
            line.color.b            = 0.0f;
            line.color.a            = 0.7f;
            line.points.push_back(make_point(leader_x_enu_, leader_y_enu_, leader_z_enu_));
            line.points.push_back(make_point(goal[0], goal[1], height_));
            array.markers.push_back(line);
        }

        marker_pub_->publish(array);
    }

    // =========================================================================
    // TIMER PRINCIPAL
    // =========================================================================
    void tick()
    {
        request_control();
        publish_markers();

        if (!control_granted_ || !has_own_odom_ || !has_leader_odom_) {
            if (!has_leader_odom_) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                    "[follower][%s] Esperando odometría del líder...",
                    drone_ns_.c_str());
            }
            return;
        }

        if (!control_started_) {
            control_started_ = true;
            reset_pid_state();
            RCLCPP_INFO(this->get_logger(),
                        "[follower][%s] Control iniciado. Siguiendo líder '%s' "
                        "con offset=(%.2f, %.2f) m",
                        drone_ns_.c_str(), leader_ns_.c_str(),
                        offset_x_, offset_y_);
        }

        const uint64_t ts = now_us();
        compute_and_publish_control(ts);
    }

    // =========================================================================
    // MIEMBROS
    // =========================================================================

    // Parámetros generales
    std::string drone_ns_;
    std::string leader_ns_;
    std::string ns_prefix_;
    std::string leader_prefix_;
    std::string odom_topic_{"odom"};
    std::string marker_frame_{"map"};

    // Vuelo y formación
    double height_{5.0};
    double offset_x_{0.5};
    double offset_y_{0.0};

    // Tolerancias
    double goal_tolerance_{0.30};
    double slowdown_radius_{1.5};

    // PID
    double kp_x_{0.9}, ki_x_{0.0}, kd_x_{0.15};
    double kp_y_{0.9}, ki_y_{0.0}, kd_y_{0.15};
    double kp_z_{0.8}, ki_z_{0.0}, kd_z_{0.10};

    double max_vx_{1.5};
    double max_vy_{1.5};
    double max_vz_{0.8};
    double max_speed_xy_{1.8};

    double integral_limit_x_{2.0};
    double integral_limit_y_{2.0};
    double integral_limit_z_{2.0};

    double control_period_ms_{50.0};

    // Estado odometría propia (ENU, desde nav_msgs)
    double current_x_{0.0};
    double current_y_{0.0};
    double current_z_{0.0};
    bool   has_own_odom_{false};

    // Estado odometría del líder (ENU, convertida desde VehicleOdometry NED)
    double leader_x_enu_{0.0};
    double leader_y_enu_{0.0};
    double leader_z_enu_{0.0};
    bool   has_leader_odom_{false};

    // Estado control
    bool control_requested_{false};
    bool control_granted_{false};
    bool control_started_{false};

    // Estado PID
    double last_control_time_{0.0};
    bool   pid_initialized_{false};
    bool   first_derivative_tick_{true};

    double ix_{0.0}, iy_{0.0}, iz_{0.0};
    double prev_ex_{0.0}, prev_ey_{0.0}, prev_ez_{0.0};

    // Interfaces ROS
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr control_client_;

    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr  ocm_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr   setpoint_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr           odom_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr    leader_odom_sub_;
};

// =============================================================================
// MAIN
// =============================================================================
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DroneFollowerNode>());
    rclcpp::shutdown();
    return 0;
}
