#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <rclcpp_action/rclcpp_action.hpp>
#include "cirtesu_msg/action/stabilize.hpp"  

class StabilizeActionServer : public rclcpp::Node {
public:
    using Stabilize = cirtesu_msg::action::Stabilize;
    using GoalHandleStabilize = rclcpp_action::ServerGoalHandle<Stabilize>;

    StabilizeActionServer() : Node("stabilize_action_server") {
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/bluerov/imu/data", 10, std::bind(&StabilizeActionServer::imu_callback, this, std::placeholders::_1));

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/bluerov/cmd_vel", 10);

        action_server_ = rclcpp_action::create_server<Stabilize>(
            this, "stabilize_robot",
            std::bind(&StabilizeActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&StabilizeActionServer::handle_cancel, this, std::placeholders::_1),
            std::bind(&StabilizeActionServer::handle_accepted, this, std::placeholders::_1));
    }

private:
    double roll_, pitch_, yaw_;
    geometry_msgs::msg::Twist cmd_vel_;
    bool imu_received_ = false;

    // Parámetros del controlador PID
    double kp_ = 1.0;
    double kd_ = 0.1;
    double ki_ = 0.05;
    double roll_error_integral_ = 0.0;
    double pitch_error_integral_ = 0.0;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp_action::Server<Stabilize>::SharedPtr action_server_;

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        tf2::Quaternion quat(msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
        tf2::Matrix3x3 mat(quat);
        mat.getRPY(roll_, pitch_, yaw_);
        imu_received_ = true;
    }

    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Stabilize::Goal> goal) {
        RCLCPP_INFO(this->get_logger(), "Stabilization Trigger Received");
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleStabilize> goal_handle) {
        RCLCPP_INFO(this->get_logger(), "Cancel stabilization request received");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(const std::shared_ptr<GoalHandleStabilize> goal_handle) {
        std::thread{std::bind(&StabilizeActionServer::execute, this, std::placeholders::_1), goal_handle}.detach();
    }

    void execute(const std::shared_ptr<GoalHandleStabilize> goal_handle) {
        rclcpp::Rate loop_rate(10);
        auto feedback = std::make_shared<Stabilize::Feedback>();
        auto result = std::make_shared<Stabilize::Result>();

        while (rclcpp::ok()) {
            if (goal_handle->is_canceling()) {
                result->success = false;
                goal_handle->canceled(result);
                RCLCPP_INFO(this->get_logger(), "Stabilization Canceled");
                return;
            }

            if (!imu_received_) {
                RCLCPP_WARN(this->get_logger(), "Waiting for IMU data...");
                loop_rate.sleep();
                continue;
            }

            double roll_error = -roll_;
            double pitch_error = -pitch_;

            // Controlador PID para roll
            roll_error_integral_ += roll_error;
            // float vel_roll = kp_ * roll_error + kd_ * (-roll_) + ki_ * roll_error_integral_;
            float vel_roll = kp_ * roll_error;
            if(vel_roll>=1.0) vel_roll=1.0;
            if(vel_roll<=-1.0) vel_roll=-1.0;
            cmd_vel_.angular.x= vel_roll;

            // Controlador PID para pitch
            pitch_error_integral_ += pitch_error;
            float vel_pitch = kp_ * pitch_error;
            // float vel_pitch = kp_ * pitch_error + kd_ * (-pitch_) + ki_ * pitch_error_integral_;
            if(vel_pitch>=1.0) vel_pitch=1.0;
            if(vel_pitch<=-1.0) vel_pitch=-1.0;
            cmd_vel_.angular.y= vel_pitch;

            // Publicar el comando de velocidad
            cmd_vel_pub_->publish(cmd_vel_);

            // Enviar feedback
            feedback->roll = roll_;
            feedback->pitch = pitch_;
            goal_handle->publish_feedback(feedback);

            // Evaluar si la estabilización es suficiente
            // if (fabs(roll_error) < 0.01 && fabs(pitch_error) < 0.01) {
            //     result->success = true;
            //     goal_handle->succeed(result);
            //     RCLCPP_INFO(this->get_logger(), "Stabilization Achieved");
            //     return;
            // }

            loop_rate.sleep();
        }
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<StabilizeActionServer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
