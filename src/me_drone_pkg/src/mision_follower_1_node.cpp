#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>

#include <std_srvs/srv/trigger.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <string>
#include <cmath>
#include <limits>
#include <algorithm>
#include <functional>

using namespace std::chrono_literals;

class DroneFollowerMissionClient : public rclcpp::Node
{
public:
    DroneFollowerMissionClient() : Node("drone_follower_mission_client")
    {
        // =========================
        // PARÁMETROS
        // =========================
        // Namespace del drone seguidor. Se usa para publicar comandos al PX4 del seguidor.
        this->declare_parameter<std::string>("drone_ns", "");

        // Odometría local del propio seguidor, normalmente publicada en ENU por Gazebo/ROS2.
        this->declare_parameter<std::string>("odom_topic", "odom");

        // Namespace/identificador del drone líder. Si está vacío, se suscribe a /fmu/out/vehicle_odometry.
        // Si vale "px4_1", se suscribe a /px4_1/fmu/out/vehicle_odometry.
        this->declare_parameter<std::string>("leader_drone_ns", "");
        this->declare_parameter<std::string>("leader_odom_base_topic", "/fmu/out/vehicle_odometry");

        this->declare_parameter<std::string>("marker_frame", "map");

        // Margen de seguimiento en metros. Si el seguidor está dentro de este radio XY respecto
        // a la referencia del líder, no genera velocidad horizontal.
        this->declare_parameter<double>("follow_margin", 0.5);

        // Offset opcional respecto al líder, expresado en ENU.
        // Ejemplo: offset_x=-1.0 deja al seguidor 1 m al Oeste del líder si ambos usan frame ENU común.
        this->declare_parameter<double>("leader_offset_x", 0.0);
        this->declare_parameter<double>("leader_offset_y", 0.0);
        this->declare_parameter<double>("leader_offset_z", 0.0);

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
        this->declare_parameter<double>("max_vx", 1.5);
        this->declare_parameter<double>("max_vy", 1.5);
        this->declare_parameter<double>("max_vz", 0.8);
        this->declare_parameter<double>("max_speed_xy", 1.8);

        // Anti-windup
        this->declare_parameter<double>("integral_limit_x", 2.0);
        this->declare_parameter<double>("integral_limit_y", 2.0);
        this->declare_parameter<double>("integral_limit_z", 2.0);

        // Frecuencia control
        this->declare_parameter<double>("control_period_ms", 50.0);

        // =========================
        // LECTURA DE PARÁMETROS
        // =========================
        this->get_parameter("drone_ns", drone_ns_);
        this->get_parameter("odom_topic", odom_topic_);
        this->get_parameter("leader_drone_ns", leader_drone_ns_);
        this->get_parameter("leader_odom_base_topic", leader_odom_base_topic_);
        this->get_parameter("marker_frame", marker_frame_);

        this->get_parameter("follow_margin", follow_margin_);
        this->get_parameter("leader_offset_x", leader_offset_x_);
        this->get_parameter("leader_offset_y", leader_offset_y_);
        this->get_parameter("leader_offset_z", leader_offset_z_);

        this->get_parameter("kp_x", kp_x_);
        this->get_parameter("ki_x", ki_x_);
        this->get_parameter("kd_x", kd_x_);

        this->get_parameter("kp_y", kp_y_);
        this->get_parameter("ki_y", ki_y_);
        this->get_parameter("kd_y", kd_y_);

        this->get_parameter("kp_z", kp_z_);
        this->get_parameter("ki_z", ki_z_);
        this->get_parameter("kd_z", kd_z_);

        this->get_parameter("max_vx", max_vx_);
        this->get_parameter("max_vy", max_vy_);
        this->get_parameter("max_vz", max_vz_);
        this->get_parameter("max_speed_xy", max_speed_xy_);

        this->get_parameter("integral_limit_x", integral_limit_x_);
        this->get_parameter("integral_limit_y", integral_limit_y_);
        this->get_parameter("integral_limit_z", integral_limit_z_);

        this->get_parameter("control_period_ms", control_period_ms_);

        ns_prefix_ = make_ns_prefix(drone_ns_);
        leader_ns_prefix_ = make_ns_prefix(leader_drone_ns_);
        leader_odom_topic_ = leader_ns_prefix_ + ensure_absolute_topic(leader_odom_base_topic_);

        // =========================
        // COMUNICACIONES
        // =========================
        control_client_ = this->create_client<std_srvs::srv::Trigger>(
            ns_prefix_ + "/enable_control");

        ocm_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
            ns_prefix_ + "/fmu/in/offboard_control_mode", 10);

        setpoint_pub_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            ns_prefix_ + "/fmu/in/trajectory_setpoint", 10);

        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            ns_prefix_ + "/follower_markers", 10);

        // Posición propia del seguidor en ENU.
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            ns_prefix_ + "/" + odom_topic_,
            10,
            std::bind(&DroneFollowerMissionClient::odom_callback, this, std::placeholders::_1));

        // Posición del líder desde PX4. VehicleOdometry con pose_frame=1 suele venir en NED.
        leader_odom_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            leader_odom_topic_,
            rclcpp::SensorDataQoS(),
            std::bind(&DroneFollowerMissionClient::leader_odom_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(control_period_ms_)),
            std::bind(&DroneFollowerMissionClient::tick, this));

        RCLCPP_INFO(this->get_logger(),
                    "Nodo seguidor iniciado. follower_ns='%s' | own_odom='%s' | leader_ns='%s' | leader_topic='%s' | follow_margin=%.2f m",
                    drone_ns_.c_str(),
                    (ns_prefix_ + "/" + odom_topic_).c_str(),
                    leader_drone_ns_.c_str(),
                    leader_odom_topic_.c_str(),
                    follow_margin_);
    }

private:
    // ============================================================
    // UTILIDADES
    // ============================================================
    uint64_t now_us() const
    {
        return this->now().nanoseconds() / 1000;
    }

    static std::string make_ns_prefix(const std::string & ns)
    {
        if (ns.empty()) {
            return "";
        }
        if (ns.front() == '/') {
            return ns;
        }
        return "/" + ns;
    }

    static std::string ensure_absolute_topic(const std::string & topic)
    {
        if (topic.empty()) {
            return "/fmu/out/vehicle_odometry";
        }
        if (topic.front() == '/') {
            return topic;
        }
        return "/" + topic;
    }

    static double clamp(double value, double low, double high)
    {
        return std::max(low, std::min(value, high));
    }

    static double norm2d(double x, double y)
    {
        return std::sqrt(x * x + y * y);
    }

    static double norm3d(double x, double y, double z)
    {
        return std::sqrt(x * x + y * y + z * z);
    }

    static geometry_msgs::msg::Point make_point(double x, double y, double z = 0.0)
    {
        geometry_msgs::msg::Point p;
        p.x = x;
        p.y = y;
        p.z = z;
        return p;
    }

    static double nan_f64()
    {
        return std::numeric_limits<double>::quiet_NaN();
    }

    // ============================================================
    // CALLBACKS
    // ============================================================
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
        current_z_ = msg->pose.pose.position.z;
        has_odom_ = true;
    }

    void leader_odom_callback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
    {
        const double px = msg->position[0];
        const double py = msg->position[1];
        const double pz = msg->position[2];

        if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
            return;
        }

        // PX4 VehicleOdometry con pose_frame=1 representa normalmente posición en NED:
        //   x=Norte, y=Este, z=Abajo.
        // El control del nodo se calcula en ENU, igual que nav_msgs/Odometry:
        //   x=Este, y=Norte, z=Arriba.
        // Conversión NED -> ENU:
        //   ENU_x = NED_y
        //   ENU_y = NED_x
        //   ENU_z = -NED_z
        if (msg->pose_frame == px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED) {
            leader_x_ = py;
            leader_y_ = px;
            leader_z_ = -pz;
        } else {
            // Si PX4 entrega otro frame, se asume que ya está en un frame compatible ENU/local.
            // En SITL con pose_frame=1 se usará la rama NED anterior.
            leader_x_ = px;
            leader_y_ = py;
            leader_z_ = pz;
        }

        has_leader_odom_ = true;
    }

    // ============================================================
    // CONTROL EXTERNO
    // ============================================================
    void request_control()
    {
        if (control_requested_) {
            return;
        }

        if (!control_client_->wait_for_service(1s)) {
            RCLCPP_WARN(this->get_logger(),
                        "[%s] Servicio enable_control no disponible",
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
                                    "[%s] Control concedido",
                                    drone_ns_.c_str());
                    } else {
                        RCLCPP_WARN(this->get_logger(),
                                    "[%s] Control denegado: %s",
                                    drone_ns_.c_str(),
                                    res->message.c_str());
                    }
                } catch (const std::exception & e) {
                    RCLCPP_ERROR(this->get_logger(),
                                 "[%s] Error llamando al servicio: %s",
                                 drone_ns_.c_str(),
                                 e.what());
                }
            });

        control_requested_ = true;
    }

    // ============================================================
    // PUBLICACIÓN PX4
    // ============================================================
    void publish_offboard_control_mode(uint64_t ts)
    {
        px4_msgs::msg::OffboardControlMode msg{};
        msg.timestamp = ts;
        msg.position = false;
        msg.velocity = true;
        msg.acceleration = false;
        msg.attitude = false;
        msg.body_rate = false;
        ocm_pub_->publish(msg);
    }

    void publish_velocity_setpoint(uint64_t ts,
                                   double vx_enu, double vy_enu, double vz_enu)
    {
        px4_msgs::msg::TrajectorySetpoint sp{};
        sp.timestamp = ts;

        sp.position = {
            static_cast<float>(nan_f64()),
            static_cast<float>(nan_f64()),
            static_cast<float>(nan_f64())
        };

        // ENU -> NED para PX4
        sp.velocity = {
            static_cast<float>( vy_enu),   // NED X <-  ENU Y
            static_cast<float>( vx_enu),   // NED Y <-  ENU X
            static_cast<float>(-vz_enu)    // NED Z <- -ENU Z
        };

        sp.acceleration = {
            static_cast<float>(nan_f64()),
            static_cast<float>(nan_f64()),
            static_cast<float>(nan_f64())
        };

        sp.yaw = static_cast<float>(nan_f64());
        sp.yawspeed = 0.0f;

        setpoint_pub_->publish(sp);
    }

    void publish_zero_setpoint(uint64_t ts)
    {
        publish_offboard_control_mode(ts);
        publish_velocity_setpoint(ts, 0.0, 0.0, 0.0);
    }

    // ============================================================
    // REFERENCIA DEL LÍDER
    // ============================================================
    void compute_reference_from_leader(double & ref_x, double & ref_y, double & ref_z) const
    {
        ref_x = leader_x_ + leader_offset_x_;
        ref_y = leader_y_ + leader_offset_y_;
        //ref_z = leader_z_ + leader_offset_z_;
        ref_z = height_;
    }

    void reset_pid_state()
    {
        ix_ = 0.0;
        iy_ = 0.0;
        iz_ = 0.0;

        prev_ex_ = 0.0;
        prev_ey_ = 0.0;
        prev_ez_ = 0.0;

        pid_initialized_ = false;
        first_derivative_tick_ = true;
        last_control_time_ = this->now().seconds();
    }

    // ============================================================
    // PID Y PUBLICACIÓN DE CONTROL
    // ============================================================
    void compute_and_publish_control(uint64_t ts)
    {
        double ref_x = 0.0;
        double ref_y = 0.0;
        double ref_z = 0.0;
        compute_reference_from_leader(ref_x, ref_y, ref_z);

        double ex = ref_x - current_x_;
        double ey = ref_y - current_y_;
        double ez = ref_z - current_z_;

        const double dist_xy = norm2d(ex, ey);
        const double dist_3d = norm3d(ex, ey, ez);

        // Margen horizontal: si el seguidor ya está suficientemente cerca en XY,
        // no se corrige X/Y. La altura se sigue controlando contra la altura del líder.
        if (dist_xy <= follow_margin_) {
            ex = 0.0;
            ey = 0.0;
        }

        // dt
        const double now_s = this->now().seconds();
        double dt = now_s - last_control_time_;
        if (!pid_initialized_) {
            dt = control_period_ms_ / 1000.0;
            pid_initialized_ = true;
        }
        last_control_time_ = now_s;

        if (dt <= 1e-6) {
            dt = control_period_ms_ / 1000.0;
        }

        // PID integral con anti-windup
        ix_ += ex * dt;
        iy_ += ey * dt;
        iz_ += ez * dt;

        ix_ = clamp(ix_, -integral_limit_x_, integral_limit_x_);
        iy_ = clamp(iy_, -integral_limit_y_, integral_limit_y_);
        iz_ = clamp(iz_, -integral_limit_z_, integral_limit_z_);

        double dex = 0.0;
        double dey = 0.0;
        double dez = 0.0;

        if (!first_derivative_tick_) {
            dex = (ex - prev_ex_) / dt;
            dey = (ey - prev_ey_) / dt;
            dez = (ez - prev_ez_) / dt;
        }
        first_derivative_tick_ = false;

        prev_ex_ = ex;
        prev_ey_ = ey;
        prev_ez_ = ez;

        double vx = kp_x_ * ex + ki_x_ * ix_ + kd_x_ * dex;
        double vy = kp_y_ * ey + ki_y_ * iy_ + kd_y_ * dey;
        double vz = kp_z_ * ez + ki_z_ * iz_ + kd_z_ * dez;

        // Saturación individual por eje
        vx = clamp(vx, -max_vx_, max_vx_);
        vy = clamp(vy, -max_vy_, max_vy_);
        vz = clamp(vz, -max_vz_, max_vz_);

        // Saturación del módulo XY
        const double vxy = norm2d(vx, vy);
        if (vxy > max_speed_xy_ && vxy > 1e-9) {
            const double scale = max_speed_xy_ / vxy;
            vx *= scale;
            vy *= scale;
        }

        publish_offboard_control_mode(ts);
        publish_velocity_setpoint(ts, vx, vy, vz);

        RCLCPP_INFO(this->get_logger(),
                    "[%s] leader_ref_enu=(%.2f, %.2f, %.2f) pos_enu=(%.2f, %.2f, %.2f) dist_xy=%.2f dist_3d=%.2f margin=%.2f vel_enu=(%.2f, %.2f, %.2f)",
                    drone_ns_.c_str(),
                    ref_x, ref_y, ref_z,
                    current_x_, current_y_, current_z_,
                    dist_xy, dist_3d, follow_margin_,
                    vx, vy, vz);
    }

    // ============================================================
    // MARKERS RVIZ2
    // ============================================================
    void publish_markers()
    {
        visualization_msgs::msg::MarkerArray array;

        // Borrado previo
        {
            visualization_msgs::msg::Marker del;
            del.header.frame_id = marker_frame_;
            del.header.stamp = this->now();
            del.ns = "follower";
            del.id = 0;
            del.action = visualization_msgs::msg::Marker::DELETEALL;
            array.markers.push_back(del);
        }

        if (has_leader_odom_) {
            double ref_x = 0.0;
            double ref_y = 0.0;
            double ref_z = 0.0;
            compute_reference_from_leader(ref_x, ref_y, ref_z);

            // Posición del líder
            visualization_msgs::msg::Marker leader_marker;
            leader_marker.header.frame_id = marker_frame_;
            leader_marker.header.stamp = this->now();
            leader_marker.ns = "leader_position";
            leader_marker.id = 1;
            leader_marker.type = visualization_msgs::msg::Marker::SPHERE;
            leader_marker.action = visualization_msgs::msg::Marker::ADD;
            leader_marker.pose.position.x = leader_x_;
            leader_marker.pose.position.y = leader_y_;
            leader_marker.pose.position.z = leader_z_;
            leader_marker.pose.orientation.w = 1.0;
            leader_marker.scale.x = 0.30;
            leader_marker.scale.y = 0.30;
            leader_marker.scale.z = 0.30;
            leader_marker.color.r = 1.0f;
            leader_marker.color.g = 0.2f;
            leader_marker.color.b = 0.2f;
            leader_marker.color.a = 1.0f;
            array.markers.push_back(leader_marker);

            // Referencia real del seguidor: líder + offset
            visualization_msgs::msg::Marker ref_marker;
            ref_marker.header.frame_id = marker_frame_;
            ref_marker.header.stamp = this->now();
            ref_marker.ns = "follower_reference";
            ref_marker.id = 2;
            ref_marker.type = visualization_msgs::msg::Marker::SPHERE;
            ref_marker.action = visualization_msgs::msg::Marker::ADD;
            ref_marker.pose.position.x = ref_x;
            ref_marker.pose.position.y = ref_y;
            ref_marker.pose.position.z = ref_z;
            ref_marker.pose.orientation.w = 1.0;
            ref_marker.scale.x = 0.22;
            ref_marker.scale.y = 0.22;
            ref_marker.scale.z = 0.22;
            ref_marker.color.r = 0.0f;
            ref_marker.color.g = 0.7f;
            ref_marker.color.b = 1.0f;
            ref_marker.color.a = 1.0f;
            array.markers.push_back(ref_marker);

            // Margen de seguimiento XY alrededor de la referencia
            visualization_msgs::msg::Marker margin_marker;
            margin_marker.header.frame_id = marker_frame_;
            margin_marker.header.stamp = this->now();
            margin_marker.ns = "follow_margin";
            margin_marker.id = 3;
            margin_marker.type = visualization_msgs::msg::Marker::CYLINDER;
            margin_marker.action = visualization_msgs::msg::Marker::ADD;
            margin_marker.pose.position.x = ref_x;
            margin_marker.pose.position.y = ref_y;
            margin_marker.pose.position.z = ref_z;
            margin_marker.pose.orientation.w = 1.0;
            margin_marker.scale.x = 2.0 * follow_margin_;
            margin_marker.scale.y = 2.0 * follow_margin_;
            margin_marker.scale.z = 0.03;
            margin_marker.color.r = 0.0f;
            margin_marker.color.g = 1.0f;
            margin_marker.color.b = 0.0f;
            margin_marker.color.a = 0.25f;
            array.markers.push_back(margin_marker);

            if (has_odom_) {
                visualization_msgs::msg::Marker line;
                line.header.frame_id = marker_frame_;
                line.header.stamp = this->now();
                line.ns = "follower_error_line";
                line.id = 4;
                line.type = visualization_msgs::msg::Marker::LINE_STRIP;
                line.action = visualization_msgs::msg::Marker::ADD;
                line.pose.orientation.w = 1.0;
                line.scale.x = 0.04;
                line.color.r = 1.0f;
                line.color.g = 1.0f;
                line.color.b = 0.0f;
                line.color.a = 1.0f;
                line.points.push_back(make_point(current_x_, current_y_, current_z_));
                line.points.push_back(make_point(ref_x, ref_y, ref_z));
                array.markers.push_back(line);
            }
        }

        marker_pub_->publish(array);
    }

    // ============================================================
    // TIMER
    // ============================================================
    void tick()
    {
        request_control();
        publish_markers();

        if (!control_granted_ || !has_odom_ || !has_leader_odom_) {
            return;
        }

        const uint64_t ts = now_us();

        if (!trajectory_started_) {
            trajectory_started_ = true;
            reset_pid_state();

            RCLCPP_INFO(this->get_logger(),
                        "[%s] Seguimiento iniciado. Líder='%s' | topic='%s'",
                        drone_ns_.c_str(),
                        leader_drone_ns_.c_str(),
                        leader_odom_topic_.c_str());
        }

        compute_and_publish_control(ts);
    }

private:
    // Parámetros generales
    std::string drone_ns_;
    std::string ns_prefix_;
    std::string odom_topic_{"odom"};
    std::string marker_frame_{"map"};

    std::string leader_drone_ns_;
    std::string leader_ns_prefix_;
    std::string leader_odom_base_topic_{"/fmu/out/vehicle_odometry"};
    std::string leader_odom_topic_{"/fmu/out/vehicle_odometry"};

    double follow_margin_{0.5};
    double leader_offset_x_{0.0};
    double leader_offset_y_{0.0};
    double leader_offset_z_{0.0};

    double height_{5.0};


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

    // Estado odom propio del seguidor, en ENU
    double current_x_{0.0};
    double current_y_{0.0};
    double current_z_{0.0};
    bool has_odom_{false};

    // Estado odom del líder, convertido a ENU
    double leader_x_{0.0};
    double leader_y_{0.0};
    double leader_z_{0.0};
    bool has_leader_odom_{false};

    // Estado control
    bool control_requested_{false};
    bool control_granted_{false};
    bool trajectory_started_{false};

    // Estado PID
    double last_control_time_{0.0};
    bool pid_initialized_{false};
    bool first_derivative_tick_{true};

    double ix_{0.0}, iy_{0.0}, iz_{0.0};
    double prev_ex_{0.0}, prev_ey_{0.0}, prev_ez_{0.0};

    // ROS interfaces
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr control_client_;

    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr ocm_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr leader_odom_sub_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DroneFollowerMissionClient>());
    rclcpp::shutdown();
    return 0;
}
