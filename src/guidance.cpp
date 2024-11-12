#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp" 
#include "cirtesu_msg/srv/linear_path_req.hpp"
#include "cirtesu_msg/srv/mode.hpp"
#include "bluerov_mav2ros/srv/set_mode.hpp"
#include "path_generator.hpp"
#include <nav_msgs/msg/path.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "cirtesu_msg/action/follow_path.hpp"
#include <rclcpp_action/rclcpp_action.hpp>

class Guidance : public rclcpp::Node {
public:
    Guidance() : Node("guidance") {
        // Inicializar servicios
        trigger_ = this->create_service<std_srvs::srv::Trigger>(
            "start_follow_path", std::bind(&Guidance::handle_trigger_follow_path, this, std::placeholders::_1, std::placeholders::_2));
            
        mode_ = this->create_service<cirtesu_msg::srv::Mode>(
            "set_mode", std::bind(&Guidance::handle_set_mode, this, std::placeholders::_1, std::placeholders::_2));

        linear_path_req_ = this->create_service<cirtesu_msg::srv::LinearPathReq>(
            "plan_linear_path", std::bind(&Guidance::handle_linear_plan_path, this, std::placeholders::_1, std::placeholders::_2));

        mav2ros_ = this->create_client<bluerov_mav2ros::srv::SetMode>("setmode");
        
        path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("path", 10);

        action_client_ = rclcpp_action::create_client<cirtesu_msg::action::FollowPath>(this, "follow_path");

        


        RCLCPP_INFO(this->get_logger(), "Guidance initialized");
    }

private:
    nav_msgs::msg::Path path_msg;
    float path_tolerance;
    bool change_mode(const std::string& command) {
        auto request = std::make_shared<bluerov_mav2ros::srv::SetMode::Request>();
        if (command == "manual") {
            RCLCPP_INFO(this->get_logger(), "Pilot changing to MANUAL mode ...");
            request->data = "manual";
        } else if (command == "stabilize") {
            RCLCPP_INFO(this->get_logger(), "Pilot changing to STABILIZE mode ...");
            request->data = "stabilize";
        } else if (command == "depth_hold") {
            RCLCPP_INFO(this->get_logger(), "Pilot changing to DEPTH HOLD mode ...");
            request->data = "alt_hold";
        } else if (command == "pos_hold") {
            RCLCPP_INFO(this->get_logger(), "Pilot changing to POSITION HOLD mode ...");
            request->data = "poshold";
        } else if (command == "go_home") {
            RCLCPP_INFO(this->get_logger(), "Pilot changing to GO HOME mode ...");
            // llamar accion go home
            return false;
        } else if (command == "go_surface") {
            RCLCPP_INFO(this->get_logger(), "Pilot changing to GO SURFACE mode ...");
            // llamar accion go home
            return false;
        } else if (command == "follow_path") {
            RCLCPP_INFO(this->get_logger(), "Pilot changing to FOLLOW PATH mode ...");
            // llamar accion go home
            return false;
        } else if (command == "set_point") {
            RCLCPP_INFO(this->get_logger(), "Pilot changing to SET POINT mode ...");
            // llamar accion go home
            return false;
        } else if (command == "manipulation") {
            RCLCPP_INFO(this->get_logger(), "Pilot changing to MANIPULATION mode ...");
            // llamar accion go home
            return false;
        } else {
            RCLCPP_ERROR(this->get_logger(), "MODE NOT FOUND");
            return false;  // Salir si el modo no es válido
        }
        auto future = mav2ros_->async_send_request(request);
        return true;
    }
    
    // Métodos para manejar cada servicio
    void handle_trigger_follow_path(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        // Esperar a que el servidor de acción esté disponible
        if (!action_client_->wait_for_action_server(std::chrono::seconds(3))) {
            RCLCPP_ERROR(this->get_logger(), "Servidor de acción follow_path no disponible.");
            response->success = false;
            response->message = "Error: Servidor de acción no disponible.";
            return;
        }

        // Definir el objetivo del path
        auto goal_msg = cirtesu_msg::action::FollowPath::Goal();
        goal_msg.path = path_msg;
        goal_msg.tolerance = path_tolerance;

        RCLCPP_INFO(this->get_logger(), "Enviando objetivo de path al servidor de acción follow_path...");

        // Enviar el objetivo y definir los callbacks
        auto send_goal_options = rclcpp_action::Client<cirtesu_msg::action::FollowPath>::SendGoalOptions();
        send_goal_options.result_callback = 
            std::bind(&Guidance::result_callback, this, std::placeholders::_1);

        action_client_->async_send_goal(goal_msg, send_goal_options);

        // Responder al servicio de Trigger
        response->success = true;
        response->message = "Acción follow_path iniciada.";
    }
    void result_callback(const rclcpp_action::ClientGoalHandle<cirtesu_msg::action::FollowPath>::WrappedResult & result) {
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_INFO(this->get_logger(), "Path completed.");
            RCLCPP_INFO(this->get_logger(), "Waiting for a Path ...");
        } else {
            RCLCPP_ERROR(this->get_logger(), "Error en el seguimiento del path.");
        }
    }

    void handle_set_mode(
        const std::shared_ptr<cirtesu_msg::srv::Mode::Request> request,
        std::shared_ptr<cirtesu_msg::srv::Mode::Response> response)  {

        RCLCPP_INFO(this->get_logger(), "Received request to set mode: %s", request->mode.c_str());
        bool success_change_mode=change_mode(request->mode);
        response->success = success_change_mode;
    }

    void handle_linear_plan_path(const std::shared_ptr<cirtesu_msg::srv::LinearPathReq::Request> request,
                         std::shared_ptr<cirtesu_msg::srv::LinearPathReq::Response> response) {
        // Implementar la lógica del servicio 2
        RCLCPP_INFO(this->get_logger(), "Received request for linear_plan_path");
        RCLCPP_INFO(this->get_logger(), "Planning linear path ...");
        path_msg = generate_linear_path(request->x_origin, request->y_origin, request->z_origin, request->x_goal, request->y_goal, request->z_goal, request->waypoints, request->yaw, request->forward);
        path_publisher_->publish(path_msg);
        path_tolerance= request->tolerance_distance;
        response->success = true;
    }

    // Punteros de servicio
    rclcpp::Service<cirtesu_msg::srv::Mode>::SharedPtr mode_;
    rclcpp::Service<cirtesu_msg::srv::LinearPathReq>::SharedPtr linear_path_req_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trigger_;

    //punteros de accion
    rclcpp_action::Client<cirtesu_msg::action::FollowPath>::SharedPtr action_client_;

    // punteros de clientes
    rclcpp::Client<bluerov_mav2ros::srv::SetMode>::SharedPtr mav2ros_;

    // punteros de publicacion
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;


};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Guidance>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
