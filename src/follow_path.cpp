#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "cirtesu_msg/action/follow_path.hpp"
#include <cmath> 
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tuple>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>


class FollowPathActionServer : public rclcpp::Node {
public:
    using FollowPath = cirtesu_msg::action::FollowPath;
    using GoalHandleFollowPath = rclcpp_action::ServerGoalHandle<FollowPath>;
    tf2_ros::Buffer tf_buffer_{this->get_clock()};  // Pasa el reloj de ROS 2
    tf2_ros::TransformListener tf_listener_{tf_buffer_};

    FollowPathActionServer()
    : Node("follow_path_action_server") {
        action_server_ = rclcpp_action::create_server<FollowPath>(
            this,
            "follow_path",
            std::bind(&FollowPathActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&FollowPathActionServer::handle_cancel, this, std::placeholders::_1),
            std::bind(&FollowPathActionServer::handle_accepted, this, std::placeholders::_1)
        );

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/bluerov/cmd_vel", 10);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/bluerov/navigator/odometry", 10, std::bind(&FollowPathActionServer::odom_callback, this, std::placeholders::_1)
        );
    }

private:
    rclcpp_action::Server<FollowPath>::SharedPtr action_server_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    geometry_msgs::msg::Pose robot_pose_;

    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const FollowPath::Goal> goal) {
        RCLCPP_INFO(this->get_logger(), "Goal accepted");
        (void)uuid;
        // Validar el path si es necesario
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandleFollowPath> goal_handle) {
        RCLCPP_INFO(this->get_logger(), "Cancel request received");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(const std::shared_ptr<GoalHandleFollowPath> goal_handle) {
        std::thread{std::bind(&FollowPathActionServer::execute, this, std::placeholders::_1), goal_handle}.detach();
    }

    void execute(const std::shared_ptr<GoalHandleFollowPath> goal_handle) {
        const auto goal = goal_handle->get_goal();
        auto feedback = std::make_shared<FollowPath::Feedback>();
        auto result = std::make_shared<FollowPath::Result>();
        // auto [error, error_mag, yaw_error] = calculate_error(robot_pose_, goal->path.poses[0].pose);

        int pose_index = 0;
        for (const auto &pose : goal->path.poses) {
            // Calcular el error antes de entrar en el ciclo
            auto error_data = calculate_error(robot_pose_, goal->path.poses[pose_index].pose);  // Guarda el resultado de la función
            auto error = std::get<0>(error_data);  // Desestructura la tupla manualmente
            auto error_mag = std::get<1>(error_data);
            auto yaw_error = std::get<2>(error_data);
            RCLCPP_INFO(this->get_logger(), "At pose %d: Position (x: %.2f, y: %.2f, z: %.2f)", 
                pose_index, pose.pose.position.x, pose.pose.position.y, pose.pose.position.z);
            pose_index++;
            while(error_mag>0.9){
                RCLCPP_INFO(this->get_logger(), "Error_mag: %f)", error_mag);
                // Recalcular el error en cada iteración del ciclo
                error_data = calculate_error(robot_pose_, pose.pose);  // Recalcular el error
                error = std::get<0>(error_data);  // Actualizar error
                error_mag = std::get<1>(error_data);  // Actualizar error_mag
                yaw_error = std::get<2>(error_data);  // Actualizar yaw_error

                // Actualizar feedback con el error calculado
                feedback->error = error;
                goal_handle->publish_feedback(feedback);

                // Lógica de control para publicar velocidades en /cmd_vel
                geometry_msgs::msg::Twist cmd_vel;
                cmd_vel = calculate_control_command(error, yaw_error); // Método de control
                cmd_vel_pub_->publish(cmd_vel);

                // Comprobar si se ha cancelado la acción
                if (goal_handle->is_canceling()) {
                    result->success = false;
                    goal_handle->canceled(result);
                    RCLCPP_INFO(this->get_logger(), "Goal canceled");
                    return;
                }

                rclcpp::Rate(10).sleep();  // Control de frecuencia
            }
        }

        result->success = true;
        goal_handle->succeed(result);
        RCLCPP_INFO(this->get_logger(), "Goal succeeded");
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // Actualizar la pose del robot con la odometría
        robot_pose_ = msg->pose.pose;
    }

    std::tuple<geometry_msgs::msg::Pose, double, double> calculate_error(
    const geometry_msgs::msg::Pose& robot_pose, 
    const geometry_msgs::msg::Pose& goal_pose){
        geometry_msgs::msg::Pose error;
        
        // Calcular la diferencia en la posición (x, y, z)
        error.position.x = robot_pose.position.x - goal_pose.position.x;
        error.position.y = robot_pose.position.y - goal_pose.position.y;
        error.position.z = robot_pose.position.z - goal_pose.position.z;

        double error_mag= sqrt(pow(error.position.x, 2) + pow(error.position.y, 2) + pow(error.position.z, 2));
        RCLCPP_INFO(this->get_logger(), "Error_mag dentro de la funcion: %f)", error_mag);

        // Calcular el error en yaw (orientación)
        tf2::Quaternion robot_q(robot_pose.orientation.x, robot_pose.orientation.y, robot_pose.orientation.z, robot_pose.orientation.w);
        tf2::Quaternion goal_q(goal_pose.orientation.x, goal_pose.orientation.y, goal_pose.orientation.z, goal_pose.orientation.w);

        double robot_roll, robot_pitch, robot_yaw;
        double goal_roll, goal_pitch, goal_yaw;

        // Convertir quaternions a RPY
        tf2::Matrix3x3(robot_q).getRPY(robot_roll, robot_pitch, robot_yaw);
        tf2::Matrix3x3(goal_q).getRPY(goal_roll, goal_pitch, goal_yaw);

        // Calcular el error en yaw
        double yaw_error = goal_yaw - robot_yaw;

        // Normalizar el error de yaw entre -pi y pi
        if (yaw_error > M_PI) yaw_error -= 2 * M_PI;
        if (yaw_error < -M_PI) yaw_error += 2 * M_PI;

        return std::make_tuple(error, error_mag, yaw_error);
        }


    geometry_msgs::msg::Twist calculate_control_command(const geometry_msgs::msg::Pose &error, double yaw_error) {
        geometry_msgs::msg::Twist cmd_vel;
        // Transforma el error de posición al marco `base_link`
        try {
            geometry_msgs::msg::TransformStamped transform_stamped;
            // transform_stamped = tf_buffer_.lookupTransform("base_link", "world_ned", tf2::TimePointZero, tf2::Duration(1.0));
            transform_stamped = tf_buffer_.lookupTransform("world_ned", "bluerov/base_link", tf2::TimePointZero, std::chrono::seconds(1));


            geometry_msgs::msg::Pose error_in_base_link;
            tf2::doTransform(error, error_in_base_link, transform_stamped);

            // Ahora el error está en `base_link`, y se puede usar en el controlador
            float vel_x = -0.4 * error_in_base_link.position.x;
            float vel_y = -0.4 * error_in_base_link.position.y;
            float vel_z = 0.4 * error_in_base_link.position.z;
            if(vel_x>=1.0) vel_x=1.0;
            if(vel_x<=-1.0) vel_x=-1.0;
            if(vel_y>=1.0) vel_y=1.0;
            if(vel_y<=-1.0) vel_y=-1.0;
            if(vel_z>=1.0) vel_z=1.0;
            if(vel_z<=-1.0) vel_z=-1.0;
            cmd_vel.linear.x = vel_x;
            cmd_vel.linear.y = vel_y;
            cmd_vel.linear.z = vel_z;
            cmd_vel.angular.z = 0.2 * yaw_error; // Usar yaw_error directamente si ya está en `base_link`

        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(this->get_logger(), "Could not transform error to base_link: %s", ex.what());
        }
        return cmd_vel;
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FollowPathActionServer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
