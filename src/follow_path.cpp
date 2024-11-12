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
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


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
        
        //Declara parametros del controlador
        this->declare_parameter<float>("kp", 0.45f);
        this->declare_parameter<float>("kp_z", 0.7f);
        this->declare_parameter<float>("max_speed", 1.0f);
        this->declare_parameter<float>("min_speed", 0.3f);
        this->declare_parameter<float>("max_pose_x", 5.5f);
        this->declare_parameter<float>("max_pose_y", 3.5f);
        this->declare_parameter<float>("max_pose_z", 4.5f);

        // Obtener valores de los parámetros
        kp_ = this->get_parameter("kp").as_double();
        kp_z_ = this->get_parameter("kp_z").as_double();
        max_speed_ = this->get_parameter("max_speed").as_double();
        min_speed_ = this->get_parameter("min_speed").as_double();
        max_pose_x_ = this->get_parameter("max_pose_x").as_double();
        max_pose_y_ = this->get_parameter("max_pose_y").as_double();
        max_pose_z_ = this->get_parameter("max_pose_z").as_double();

        // Mostrar los parámetros cargados
        RCLCPP_INFO(this->get_logger(), "Controlador PID cargado con kp: %f, kp_z: %f", kp_, kp_z_);
        RCLCPP_INFO(this->get_logger(), "Velocidad máxima: %f, Velocidad mínima en el plano XY: %f", max_speed_, min_speed_);
        RCLCPP_INFO(this->get_logger(), "Max_position_x: %f, Max_position_y: %f, , Max_position_y: %f", max_pose_x_, max_pose_y_, max_pose_z_);
    }

private:
    rclcpp_action::Server<FollowPath>::SharedPtr action_server_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    geometry_msgs::msg::Pose robot_pose_;
    // Variables para almacenar los valores de los parámetros
    float kp_;
    float kp_z_;
    float max_speed_;
    float min_speed_;
    float max_pose_x_;
    float max_pose_y_;
    float max_pose_z_;

    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const FollowPath::Goal> goal) {
        
        for (const auto& pose_stamped : goal->path.poses) {
            double x = pose_stamped.pose.position.x;
            double y = pose_stamped.pose.position.y;
            double z = pose_stamped.pose.position.z;

            // Comprobar si los valores están dentro del rango absoluto permitido
            if (std::abs(x) > max_pose_x_ || std::abs(y) > max_pose_y_ || z < 0 || z > max_pose_z_) {
                RCLCPP_WARN(this->get_logger(), "Goal rejected: Pose out of bounds. x: %f, y: %f, z: %f", x, y, z);
                return rclcpp_action::GoalResponse::REJECT;
            }
        }
        
        RCLCPP_INFO(this->get_logger(), "Goal accepted");
        (void)uuid;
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
        int num_poses = static_cast<int>(goal->path.poses.size());

        int pose_index = 0;
        for (const auto &pose : goal->path.poses) {
            // Calcular el error antes de entrar en el ciclo
            auto error_data = calculate_error(robot_pose_, goal->path.poses[pose_index].pose);  // Guarda el resultado de la función
            auto error_position = std::get<0>(error_data);  // Desestructura la tupla manualmente
            auto error_rpy = std::get<1>(error_data);  // Desestructura la tupla manualmente
            auto error_mag = std::get<2>(error_data);
            double yaw_error= error_rpy.z;


            pose_index++;
            while(error_mag>goal->tolerance){
                // Recalcular el error en cada iteración del ciclo
                error_data = calculate_error(robot_pose_, goal->path.poses[pose_index].pose);  // Guarda el resultado de la función
                error_position = std::get<0>(error_data);  // Desestructura la tupla manualmente
                error_rpy = std::get<1>(error_data);  // Desestructura la tupla manualmente
                error_mag = std::get<2>(error_data);
                yaw_error= error_rpy.z;

                // Actualizar feedback con el error calculado
                feedback->error_position = error_position;
                feedback->error_rpy = error_rpy;
                feedback->actual_pose = pose_index;
                feedback->total_poses = num_poses;
                goal_handle->publish_feedback(feedback);

                // Lógica de control para publicar velocidades en /cmd_vel
                geometry_msgs::msg::Twist cmd_vel;
                cmd_vel = calculate_control_command(error_position, yaw_error); // Método de control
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

    std::tuple<geometry_msgs::msg::Vector3, geometry_msgs::msg::Vector3, double> calculate_error(
    const geometry_msgs::msg::Pose& robot_pose, 
    const geometry_msgs::msg::Pose& goal_pose){
        geometry_msgs::msg::Vector3 error_position;
        geometry_msgs::msg::Vector3 error_rpy;
        
        // Calcular la diferencia en la posición (x, y, z)
        error_position.x = robot_pose.position.x - goal_pose.position.x;
        error_position.y = robot_pose.position.y - goal_pose.position.y;
        error_position.z = robot_pose.position.z - goal_pose.position.z;

        double error_mag= sqrt(pow(error_position.x, 2) + pow(error_position.y, 2) + pow(error_position.z, 2));
        // RCLCPP_INFO(this->get_logger(), "Error_mag dentro de la funcion: %f)", error_mag);

        // Calcular el error en yaw (orientación)
        tf2::Quaternion robot_q(robot_pose.orientation.x, robot_pose.orientation.y, robot_pose.orientation.z, robot_pose.orientation.w);
        tf2::Quaternion goal_q(goal_pose.orientation.x, goal_pose.orientation.y, goal_pose.orientation.z, goal_pose.orientation.w);

        double robot_roll, robot_pitch, robot_yaw;
        double goal_roll, goal_pitch, goal_yaw;

        // Convertir quaternions a RPY
        tf2::Matrix3x3(robot_q).getRPY(robot_roll, robot_pitch, robot_yaw);
        tf2::Matrix3x3(goal_q).getRPY(goal_roll, goal_pitch, goal_yaw);

        // Normalizar el error de yaw entre -pi y pi
        double yaw_error = goal_yaw - robot_yaw;
        if (yaw_error > M_PI) yaw_error -= 2 * M_PI;
        if (yaw_error < -M_PI) yaw_error += 2 * M_PI;

        error_rpy.x= goal_roll - robot_roll;
        error_rpy.y= goal_pitch - robot_pitch;
        error_rpy.z= yaw_error;

        return std::make_tuple(error_position, error_rpy, error_mag);
        }


    geometry_msgs::msg::Twist calculate_control_command(const geometry_msgs::msg::Vector3 &error, double yaw_error) {
        geometry_msgs::msg::Twist cmd_vel;
        // Transforma el error de posición al marco `base_link`
        try {
            geometry_msgs::msg::TransformStamped transform_stamped;
            // transform_stamped = tf_buffer_.lookupTransform("base_link", "world_ned", tf2::TimePointZero, tf2::Duration(1.0));
            transform_stamped = tf_buffer_.lookupTransform("bluerov/base_link", "world_ned", tf2::TimePointZero, std::chrono::seconds(1));

            tf2::Quaternion q(
            transform_stamped.transform.rotation.x,
            transform_stamped.transform.rotation.y,
            transform_stamped.transform.rotation.z,
            transform_stamped.transform.rotation.w
            );

            // Convertir el cuaternión a una matriz de rotación
            tf2::Matrix3x3 rotation_matrix(q);

            // Crear un vector para `error` en NED
            tf2::Vector3 error_vector_ned(error.x, error.y, error.z);

            // Aplicar solo la rotación al vector de error
            tf2::Vector3 error_vector_base_link = rotation_matrix * error_vector_ned;          

            // Ahora el error está en `base_link`, y se puede usar en el controlador
            float vel_x = -kp_ * error_vector_base_link.x();
            float vel_y = -kp_ * error_vector_base_link.y();
            float vel_z = kp_z_ * error_vector_base_link.z();

            // Limitar la velocidad a la velocidad máxima permitida
            vel_x = std::clamp(vel_x, -max_speed_, max_speed_);
            vel_y = std::clamp(vel_y, -max_speed_, max_speed_);
            vel_z = std::clamp(vel_z, -max_speed_, max_speed_);

            float speed_magnitude = std::hypot(vel_x, vel_y);

            // Ajustar velocidad para respetar la velocidad mínima
            if (speed_magnitude < min_speed_ && speed_magnitude > 0.0) {
                vel_x = (vel_x / speed_magnitude) * min_speed_;
                vel_y = (vel_y / speed_magnitude) * min_speed_;
            } 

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
