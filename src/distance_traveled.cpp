#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <cirtesu_msg/action/distance_traveled.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <math.h>

class DistanceTraveledActionServer : public rclcpp::Node {
public:
    using DistanceTraveled = cirtesu_msg::action::DistanceTraveled;
    using GoalHandleDistanceTraveled = rclcpp_action::ServerGoalHandle<DistanceTraveled>;

    DistanceTraveledActionServer()
    : Node("distance_traveled_action_server"),
      total_distance_xy_(0.0),
      goal_active_(false),
      first_message_(true) {
        // Crear suscriptor al tópico de odometría
        odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/bluerov/navigator/odometry",
            10, // QoS para suscripción
            std::bind(&DistanceTraveledActionServer::odom_callback, this, std::placeholders::_1)
        );

        // Crear temporizador para procesar la lógica a 3 Hz
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(333), // Intervalo de 333 ms (~3 Hz)
            std::bind(&DistanceTraveledActionServer::process_logic, this)
        );

        // Crear servidor de acción
        action_server_ = rclcpp_action::create_server<DistanceTraveled>(
            this,
            "/distance_traveled",
            std::bind(&DistanceTraveledActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&DistanceTraveledActionServer::handle_cancel, this, std::placeholders::_1),
            std::bind(&DistanceTraveledActionServer::handle_accepted, this, std::placeholders::_1)
        );

        RCLCPP_INFO(this->get_logger(), "Servidor de acción iniciado.");
    }

private:
    // Variables de clase
    double total_distance_xy_;
    geometry_msgs::msg::Point last_position_;
    bool first_message_;
    bool goal_active_;
    double goal_distance_;
    nav_msgs::msg::Odometry::SharedPtr last_odom_msg_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp_action::Server<DistanceTraveled>::SharedPtr action_server_;
    std::shared_ptr<GoalHandleDistanceTraveled> current_goal_handle_;
    rclcpp::TimerBase::SharedPtr timer_;

    // Callback de odometría
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        last_odom_msg_ = msg; // Guardar el último mensaje recibido
    }

    // Procesar lógica del servidor cada 3 Hz
    void process_logic() {
        if (!goal_active_ || !last_odom_msg_) {
            return;
        }

        const auto &current_position = last_odom_msg_->pose.pose.position;

        if (first_message_) {
            last_position_ = current_position;
            first_message_ = false;
            return;
        }

        // Calcular distancia en el plano XY
        double distance = calculate_distance_xy(last_position_, current_position);
        total_distance_xy_ += distance;
        last_position_ = current_position;

        // Publicar feedback
        if (current_goal_handle_ && current_goal_handle_->is_executing()) {
            auto feedback = std::make_shared<DistanceTraveled::Feedback>();
            feedback->current_distance = total_distance_xy_;
            current_goal_handle_->publish_feedback(feedback);
            RCLCPP_INFO(this->get_logger(), "Feedback: distancia recorrida = %.2f metros", total_distance_xy_);
        }

        // Verificar si se alcanzó el objetivo
        if (total_distance_xy_ >= goal_distance_) {
            RCLCPP_INFO(this->get_logger(), "Distancia objetivo alcanzada: %.2f metros", total_distance_xy_);
            publish_result(true);
            goal_active_ = false;
        }
    }

    // Manejar nuevas solicitudes de goal
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID &,
        std::shared_ptr<const DistanceTraveled::Goal> goal) {
        RCLCPP_INFO(this->get_logger(), "Recibido un nuevo goal: distancia objetivo = %.2f", goal->distance);

        if (goal_active_) {
            RCLCPP_WARN(this->get_logger(), "Ya hay un goal activo. Rechazando nuevo goal.");
            return rclcpp_action::GoalResponse::REJECT;
        }

        goal_distance_ = goal->distance;
        total_distance_xy_ = 0.0; // Reiniciar distancia
        first_message_ = true;   // Reiniciar posición inicial
        goal_active_ = true;

        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    // Manejar solicitudes de cancelación
    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandleDistanceTraveled> goal_handle) {
        RCLCPP_INFO(this->get_logger(), "Cancelando goal actual.");
        goal_active_ = false;
        auto result = std::make_shared<cirtesu_msg::action::DistanceTraveled::Result>();
        result->success = false;
        goal_handle->canceled(result);
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    // Manejar goal aceptado
    void handle_accepted(const std::shared_ptr<GoalHandleDistanceTraveled> goal_handle) {
        current_goal_handle_ = goal_handle;

        // Publicar feedback inicial
        auto feedback = std::make_shared<DistanceTraveled::Feedback>();
        feedback->current_distance = total_distance_xy_;
        current_goal_handle_->publish_feedback(feedback);

        RCLCPP_INFO(this->get_logger(), "Iniciando seguimiento del goal.");
    }

    // Publicar resultado
    void publish_result(bool success) {
        auto result = std::make_shared<DistanceTraveled::Result>();
        result->success = success;

        if (current_goal_handle_) {
            current_goal_handle_->succeed(result);
        }

        RCLCPP_INFO(this->get_logger(), "Resultado publicado: %s", success ? "SUCCESS" : "FAILURE");
    }

    // Calcular distancia euclidiana en el plano XY
    double calculate_distance_xy(const geometry_msgs::msg::Point &p1, const geometry_msgs::msg::Point &p2) {
        return sqrt(pow(p2.x - p1.x, 2) + pow(p2.y - p1.y, 2));
    }
};

// Main
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DistanceTraveledActionServer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
