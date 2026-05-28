#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <me_drone_pkg/action/follow_waypoints.hpp>

#include <vector>
#include <string>
#include <memory>
#include <chrono>
#include <cmath>

using namespace std::chrono_literals;

class LetterFormationActionClient : public rclcpp::Node
{
public:
    using FollowWaypoints = me_drone_pkg::action::FollowWaypoints;
    using GoalHandleFollowWaypoints =
        rclcpp_action::ClientGoalHandle<FollowWaypoints>;

    struct Trajectory2D
    {
        std::string name;
        std::vector<double> x;
        std::vector<double> y;
    };

    LetterFormationActionClient()
    : Node("letter_formation_action_client")
    {
        declare_parameter<double>("height", 8.0);
        declare_parameter<double>("goal_tolerance", 0.15);
        declare_parameter<double>("slowdown_radius", 0.4);
        declare_parameter<int>("repetitions", 5);

        declare_parameter<double>("x_offset", 0.0);
        declare_parameter<double>("y_offset", 0.0);

        declare_parameter<double>("letter_width", 3.0);
        declare_parameter<double>("letter_height", 4.0);
        declare_parameter<double>("letter_spacing", 1.2);

        declare_parameter<double>("infinity_width", 5.0);
        declare_parameter<double>("infinity_height", 2.0);
        declare_parameter<int>("infinity_samples", 40);
        declare_parameter<double>("infinity_y_offset", -3.0);

        get_parameter("height", height_);
        get_parameter("goal_tolerance", goal_tolerance_);
        get_parameter("slowdown_radius", slowdown_radius_);
        get_parameter("repetitions", repetitions_);

        get_parameter("x_offset", x_offset_);
        get_parameter("y_offset", y_offset_);

        get_parameter("letter_width", letter_width_);
        get_parameter("letter_height", letter_height_);
        get_parameter("letter_spacing", letter_spacing_);

        get_parameter("infinity_width", infinity_width_);
        get_parameter("infinity_height", infinity_height_);
        get_parameter("infinity_samples", infinity_samples_);
        get_parameter("infinity_y_offset", infinity_y_offset_);

        action_names_ = {
            "/follow_waypoints",
            "/px4_1/follow_waypoints",
            "/px4_2/follow_waypoints",
            "/px4_3/follow_waypoints",
            "/px4_4/follow_waypoints"
        };

        for (const auto & action_name : action_names_) {
            clients_.push_back(
                rclcpp_action::create_client<FollowWaypoints>(this, action_name)
            );
        }

        build_trajectories();

        start_timer_ = create_wall_timer(
            1s,
            std::bind(&LetterFormationActionClient::start_once, this)
        );

        RCLCPP_INFO(
            get_logger(),
            "Nodo action client de trayectorias WUAS + infinito iniciado."
        );
    }

private:
    // ============================================================
    // Construcción hardcodeada de trayectorias
    // ============================================================
    void build_trajectories()
    {
        trajectories_.clear();

        const double W = letter_width_;
        const double H = letter_height_;
        const double S = letter_spacing_;

        const double x_w = x_offset_;
        const double x_u = x_w + W + S;
        const double x_a = x_u + W + S;
        const double x_s = x_a + W + S;

        const double y_base = y_offset_;

        /*
            W:
            Trazo tipo:
              arriba izq -> abajo valle 1 -> arriba centro -> abajo valle 2 -> arriba der
        */
        trajectories_.push_back({
            "W",
            {
                x_w + 0.0,
                x_w + 0.25 * W,
                x_w + 0.50 * W,
                x_w + 0.75 * W,
                x_w + 1.00 * W
            },
            {
                y_base + H,
                y_base + 0.0,
                y_base + H,
                y_base + 0.0,
                y_base + H
            }
        });

        /*
            U:
            Baja por la izquierda, recorre la base, sube por la derecha.
        */
        trajectories_.push_back({
            "U",
            {
                x_u + 0.0,
                x_u + 0.0,
                x_u + 0.50 * W,
                x_u + 1.00 * W,
                x_u + 1.00 * W
            },
            {
                y_base + H,
                y_base + 0.0,
                y_base + 0.0,
                y_base + 0.0,
                y_base + H
            }
        });

        /*
            A:
            Sube por diagonal izquierda, baja por diagonal derecha.
            Se añade una barra interior como waypoint intermedio aproximado.
            Ojo: al ser una trayectoria continua, el drone pasará por la barra
            como parte del camino, no dibuja una barra separada con lifting.
        */
        trajectories_.push_back({
            "A",
            {
                x_a + 0.0,
                x_a + 0.50 * W,
                x_a + 1.00 * W,
                x_a + 0.70 * W,
                x_a + 0.30 * W
            },
            {
                y_base + 0.0,
                y_base + H,
                y_base + 0.0,
                y_base + 0.45 * H,
                y_base + 0.45 * H
            }
        });

        /*
            S:
            Aproximación poligonal:
            arriba derecha -> arriba izquierda -> centro izquierda
            -> centro derecha -> abajo derecha -> abajo izquierda
        */
        trajectories_.push_back({
            "S",
            {
                x_s + 1.00 * W,
                x_s + 0.00 * W,
                x_s + 0.00 * W,
                x_s + 1.00 * W,
                x_s + 1.00 * W,
                x_s + 0.00 * W
            },
            {
                y_base + H,
                y_base + H,
                y_base + 0.50 * H,
                y_base + 0.50 * H,
                y_base + 0.00 * H,
                y_base + 0.00 * H
            }
        });

        /*
            Infinito:
            Curva tipo lemniscata en el plano x-y.
            Se coloca centrada bajo WUAS.
        */
        Trajectory2D infinity;
        infinity.name = "infinity";

        const double x_inf_center = x_offset_ + 0.5 * (4.0 * W + 3.0 * S);
        const double y_inf_center = y_offset_ + infinity_y_offset_;

        const int n = std::max(8, infinity_samples_);

        for (int i = 0; i <= n; ++i) {
            const double t = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(n);

            /*
                Parametrización sencilla:
                x = a sin(t)
                y = b sin(t) cos(t)

                Esto genera una forma de ocho tumbado.
            */
            const double x = x_inf_center + 0.5 * infinity_width_ * std::sin(t);
            const double y = y_inf_center + infinity_height_ * std::sin(t) * std::cos(t);

            infinity.x.push_back(x);
            infinity.y.push_back(y);
        }

        trajectories_.push_back(infinity);
    }

    // ============================================================
    // Arranque
    // ============================================================
    void start_once()
    {
        start_timer_->cancel();

        if (clients_.size() != trajectories_.size()) {
            RCLCPP_ERROR(
                get_logger(),
                "Número de clientes (%zu) distinto del número de trayectorias (%zu).",
                clients_.size(),
                trajectories_.size()
            );
            return;
        }

        RCLCPP_INFO(get_logger(), "Esperando a los action servers...");

        for (std::size_t i = 0; i < clients_.size(); ++i) {
            const bool available = clients_[i]->wait_for_action_server(10s);

            if (!available) {
                RCLCPP_ERROR(
                    get_logger(),
                    "No está disponible el action server: %s",
                    action_names_[i].c_str()
                );
                return;
            }

            RCLCPP_INFO(
                get_logger(),
                "Action server disponible: %s",
                action_names_[i].c_str()
            );
        }

        send_all_trajectories();
    }

    // ============================================================
    // Envío simultáneo de las 5 trayectorias
    // ============================================================
    void send_all_trajectories()
    {
        goals_done_.assign(clients_.size(), false);
        goals_success_.assign(clients_.size(), false);

        RCLCPP_INFO(
            get_logger(),
            "Enviando trayectorias completas W, U, A, S e infinito."
        );

        for (std::size_t i = 0; i < clients_.size(); ++i) {
            send_trajectory_to_drone(i, trajectories_[i]);
        }
    }

    void send_trajectory_to_drone(std::size_t drone_idx, const Trajectory2D & trajectory)
    {
        if (trajectory.x.empty() || trajectory.x.size() != trajectory.y.size()) {
            RCLCPP_ERROR(
                get_logger(),
                "Trayectoria '%s' inválida: x e y deben tener la misma longitud y no estar vacíos.",
                trajectory.name.c_str()
            );

            goals_done_[drone_idx] = true;
            goals_success_[drone_idx] = false;
            check_all_finished();
            return;
        }

        FollowWaypoints::Goal goal_msg;
        goal_msg.x = trajectory.x;
        goal_msg.y = trajectory.y;
        goal_msg.height = height_;
        goal_msg.goal_tolerance = goal_tolerance_;
        goal_msg.slowdown_radius = slowdown_radius_;
        goal_msg.repetitions = static_cast<uint32_t>(std::max(1, repetitions_));

        RCLCPP_INFO(
            get_logger(),
            "Drone %zu | action=%s | trayectoria='%s' | waypoints=%zu | height=%.2f",
            drone_idx + 1,
            action_names_[drone_idx].c_str(),
            trajectory.name.c_str(),
            trajectory.x.size(),
            height_
        );

        for (std::size_t k = 0; k < trajectory.x.size(); ++k) {
            RCLCPP_INFO(
                get_logger(),
                "  %s WP %zu: x=%.2f, y=%.2f, z=%.2f",
                trajectory.name.c_str(),
                k,
                trajectory.x[k],
                trajectory.y[k],
                height_
            );
        }

        auto send_goal_options =
            rclcpp_action::Client<FollowWaypoints>::SendGoalOptions();

        send_goal_options.goal_response_callback =
            [this, drone_idx](const GoalHandleFollowWaypoints::SharedPtr & goal_handle)
            {
                if (!goal_handle) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "Goal rechazado por drone %zu",
                        drone_idx + 1
                    );

                    goals_done_[drone_idx] = true;
                    goals_success_[drone_idx] = false;
                    check_all_finished();
                    return;
                }

                RCLCPP_INFO(
                    get_logger(),
                    "Goal aceptado por drone %zu",
                    drone_idx + 1
                );
            };

        send_goal_options.feedback_callback =
            [this, drone_idx](
                GoalHandleFollowWaypoints::SharedPtr,
                const std::shared_ptr<const FollowWaypoints::Feedback> feedback)
            {
                RCLCPP_INFO_THROTTLE(
                    get_logger(),
                    *get_clock(),
                    1000,
                    "Drone %zu | waypoint=%u | distancia=%.3f | pos=(%.2f, %.2f, %.2f)",
                    drone_idx + 1,
                    feedback->current_waypoint,
                    feedback->distance_to_waypoint,
                    feedback->pose.position.x,
                    feedback->pose.position.y,
                    feedback->pose.position.z
                );
            };

        send_goal_options.result_callback =
            [this, drone_idx](const GoalHandleFollowWaypoints::WrappedResult & result)
            {
                bool success = false;

                switch (result.code) {
                    case rclcpp_action::ResultCode::SUCCEEDED:
                        success = result.result->success;

                        RCLCPP_INFO(
                            get_logger(),
                            "Drone %zu terminado | success=%s | waypoints_reached=%u | msg='%s'",
                            drone_idx + 1,
                            success ? "true" : "false",
                            result.result->waypoints_reached,
                            result.result->message.c_str()
                        );
                        break;

                    case rclcpp_action::ResultCode::ABORTED:
                        RCLCPP_ERROR(
                            get_logger(),
                            "Drone %zu: action abortada.",
                            drone_idx + 1
                        );
                        break;

                    case rclcpp_action::ResultCode::CANCELED:
                        RCLCPP_WARN(
                            get_logger(),
                            "Drone %zu: action cancelada.",
                            drone_idx + 1
                        );
                        break;

                    default:
                        RCLCPP_ERROR(
                            get_logger(),
                            "Drone %zu: resultado desconocido.",
                            drone_idx + 1
                        );
                        break;
                }

                goals_done_[drone_idx] = true;
                goals_success_[drone_idx] = success;

                check_all_finished();
            };

        clients_[drone_idx]->async_send_goal(goal_msg, send_goal_options);
    }

    // ============================================================
    // Comprobación final
    // ============================================================
    void check_all_finished()
    {
        for (const bool done : goals_done_) {
            if (!done) {
                return;
            }
        }

        bool all_success = true;

        for (const bool success : goals_success_) {
            if (!success) {
                all_success = false;
                break;
            }
        }

        if (all_success) {
            RCLCPP_INFO(
                get_logger(),
                "Todas las trayectorias WUAS + infinito han terminado correctamente."
            );
        } else {
            RCLCPP_ERROR(
                get_logger(),
                "Alguna trayectoria ha fallado o ha sido abortada."
            );
        }
    }

private:
    std::vector<std::string> action_names_;
    std::vector<rclcpp_action::Client<FollowWaypoints>::SharedPtr> clients_;
    std::vector<Trajectory2D> trajectories_;

    std::vector<bool> goals_done_;
    std::vector<bool> goals_success_;

    double height_{8.0};
    double goal_tolerance_{0.15};
    double slowdown_radius_{0.4};
    int repetitions_{1};

    double x_offset_{0.0};
    double y_offset_{0.0};

    double letter_width_{3.0};
    double letter_height_{4.0};
    double letter_spacing_{1.2};

    double infinity_width_{5.0};
    double infinity_height_{2.0};
    int infinity_samples_{40};
    double infinity_y_offset_{-3.0};

    rclcpp::TimerBase::SharedPtr start_timer_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<LetterFormationActionClient>();

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}