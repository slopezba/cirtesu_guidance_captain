#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp" 
#include "cirtesu_guidance_captain/srv/path_req.hpp"
#include "cirtesu_guidance_captain/srv/mode.hpp"

class Guidance : public rclcpp::Node {
public:
    Guidance() : Node("guidance") {
        // Inicializar servicios
        mode_ = this->create_service<cirtesu_guidance_captain::srv::Mode>(
            "set_mode", std::bind(&Guidance::handle_set_mode, this, std::placeholders::_1, std::placeholders::_2));

        path_req_ = this->create_service<cirtesu_guidance_captain::srv::PathReq>(
            "plan_path", std::bind(&Guidance::handle_plan_path, this, std::placeholders::_1, std::placeholders::_2));

        // Inicializar suscripciones
        path_origin_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "path_origin", 10, std::bind(&Guidance::origin_callback_pose, this, std::placeholders::_1));

        path_goal_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "path_goal", 10, std::bind(&Guidance::goal_callback_pose, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Guidance initialized");
    }

private:
    // Métodos para manejar cada servicio
    void handle_set_mode(
        const std::shared_ptr<cirtesu_guidance_captain::srv::Mode::Request> request,
        std::shared_ptr<cirtesu_guidance_captain::srv::Mode::Response> response)  {
        // Implementar la lógica del servicio 1
        RCLCPP_INFO(this->get_logger(), "Received request to set mode: %s", request->mode.c_str());
        if (request->mode == "manual") {
        response->success = true;
        }
        response->success = false;
    }

    void handle_plan_path(const std::shared_ptr<cirtesu_guidance_captain::srv::PathReq::Request> request,
                         std::shared_ptr<cirtesu_guidance_captain::srv::PathReq::Response> response) {
        // Implementar la lógica del servicio 2
        RCLCPP_INFO(this->get_logger(), "Received request for plan_path");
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
    rclcpp::Service<cirtesu_guidance_captain::srv::PathReq>::SharedPtr path_req_;

    // Punteros de suscripción
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr path_origin_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr path_goal_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Guidance>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
