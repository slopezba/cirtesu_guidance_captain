#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp" 
#include "cirtesu_guidance_captain/srv/linear_path_req.hpp"
#include "cirtesu_guidance_captain/srv/mode.hpp"
#include "bluerov_mav2ros/srv/set_mode.hpp"
#include "path_generator.hpp"
#include <nav_msgs/msg/path.hpp>

class Guidance : public rclcpp::Node {
public:
    Guidance() : Node("Guidance") {
        // Inicializar servicios
        mode_ = this->create_service<cirtesu_guidance_captain::srv::Mode>(
            "set_mode", std::bind(&Guidance::handle_set_mode, this, std::placeholders::_1, std::placeholders::_2));

        linear_path_req_ = this->create_service<cirtesu_guidance_captain::srv::LinearPathReq>(
            "plan_linear_path", std::bind(&Guidance::handle_linear_plan_path, this, std::placeholders::_1, std::placeholders::_2));

        // Inicializar suscripciones
        path_origin_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "path_origin", 10, std::bind(&Guidance::origin_callback_pose, this, std::placeholders::_1));

        path_goal_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "path_goal", 10, std::bind(&Guidance::goal_callback_pose, this, std::placeholders::_1));

        mav2ros_ = this->create_client<bluerov_mav2ros::srv::SetMode>("/bluerov/setmode");
        
        path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("path_topic", 10);

        


        RCLCPP_INFO(this->get_logger(), "Guidance initialized");
    }

private:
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
    void handle_set_mode(
        const std::shared_ptr<cirtesu_guidance_captain::srv::Mode::Request> request,
        std::shared_ptr<cirtesu_guidance_captain::srv::Mode::Response> response)  {

        RCLCPP_INFO(this->get_logger(), "Received request to set mode: %s", request->mode.c_str());
        bool success_change_mode=change_mode(request->mode);
        response->success = success_change_mode;
    }

    void handle_linear_plan_path(const std::shared_ptr<cirtesu_guidance_captain::srv::LinearPathReq::Request> request,
                         std::shared_ptr<cirtesu_guidance_captain::srv::LinearPathReq::Response> response) {
        // Implementar la lógica del servicio 2
        RCLCPP_INFO(this->get_logger(), "Received request for linear_plan_path");
        nav_msgs::msg::Path path_msg;
        RCLCPP_INFO(this->get_logger(), "Planning linear path ...");
        path_msg = generate_linear_path(request->x_origin, request->y_origin, request->z_origin, request->x_goal, request->y_goal, request->z_goal, request->waypoints, request->yaw, request->forward);
        path_publisher_->publish(path_msg);
        response->success = true;
    }

    // Callbacks para los tópicos
    void origin_callback_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Received PoseStamped message:");
        RCLCPP_INFO(this->get_logger(), "Frame ID: %s", msg->header.frame_id.c_str());
        RCLCPP_INFO(this->get_logger(), "Position - X: %.2f, Y: %.2f, Z: %.2f", 
                    msg->pose.position.x, 
                    msg->pose.position.y, 
                    msg->pose.position.z);
        RCLCPP_INFO(this->get_logger(), "Orientation - X: %.2f, Y: %.2f, Z: %.2f, W: %.2f", 
                    msg->pose.orientation.x, 
                    msg->pose.orientation.y, 
                    msg->pose.orientation.z, 
                    msg->pose.orientation.w);
        // Procesar el mensaje de PoseStamped
    }
    void goal_callback_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Received PoseStamped message:");
        RCLCPP_INFO(this->get_logger(), "Frame ID: %s", msg->header.frame_id.c_str());
        RCLCPP_INFO(this->get_logger(), "Position - X: %.2f, Y: %.2f, Z: %.2f", 
                    msg->pose.position.x, 
                    msg->pose.position.y, 
                    msg->pose.position.z);
        RCLCPP_INFO(this->get_logger(), "Orientation - X: %.2f, Y: %.2f, Z: %.2f, W: %.2f", 
                    msg->pose.orientation.x, 
                    msg->pose.orientation.y, 
                    msg->pose.orientation.z, 
                    msg->pose.orientation.w);
        // Procesar el mensaje de PoseStamped
    }

    // Punteros de servicio
    rclcpp::Service<cirtesu_guidance_captain::srv::Mode>::SharedPtr mode_;
    rclcpp::Service<cirtesu_guidance_captain::srv::LinearPathReq>::SharedPtr linear_path_req_;

    // punteros de clientes
    rclcpp::Client<bluerov_mav2ros::srv::SetMode>::SharedPtr mav2ros_;

    // Punteros de suscripción
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr path_origin_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr path_goal_;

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
