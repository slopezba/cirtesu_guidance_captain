#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <rclcpp_action/rclcpp_action.hpp>
#include "my_package/action/wall_follow.hpp"

class WallFollower : public rclcpp::Node {
public:
    using WallFollow = my_package::action::WallFollow;
    using GoalHandleWallFollow = rclcpp_action::ServerGoalHandle<WallFollow>;

    WallFollower() : Node("wall_follower") {
        // Servidor de acción
        action_server_ = rclcpp_action::create_server<WallFollow>(
            this,
            "wall_follow",
            std::bind(&WallFollower::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&WallFollower::handle_cancel, this, std::placeholders::_1),
            std::bind(&WallFollower::handle_accepted, this, std::placeholders::_1)
        );

        // Suscripción a PointCloud2
        point_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/camera/depth/points", 10,
            std::bind(&WallFollower::point_cloud_callback, this, std::placeholders::_1)
        );

        // Publicador de velocidad
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    }

private:
    rclcpp_action::Server<WallFollow>::SharedPtr action_server_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    std::shared_ptr<GoalHandleWallFollow> active_goal_;

    void point_cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        if (!active_goal_) return;

        // Convertir la nube de puntos a PCL
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);

        // Segmentar plano con RANSAC para encontrar la pared
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::SACSegmentation<pcl::PointXYZ> seg;
        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.1);  // Ajusta según el ruido y la distancia

        seg.setInputCloud(cloud);
        seg.segment(*inliers, *coefficients);

        if (inliers->indices.empty()) {
            RCLCPP_WARN(this->get_logger(), "No se encontró ninguna pared.");
            return;
        }

        // Calcular el error de yaw
        tf2::Vector3 normal(coefficients->values[0], coefficients->values[1], coefficients->values[2]);
        tf2::Vector3 forward(0.0, 0.0, 1.0);  // Eje z como referencia
        double yaw_error = normal.angle(forward);

        // Feedback del error de yaw
        auto feedback = std::make_shared<WallFollow::Feedback>();
        feedback->current_yaw_error = yaw_error;
        active_goal_->publish_feedback(feedback);

        // Control proporcional para ajustar el yaw
        double Kp_yaw = 0.3;
        double angular_z = Kp_yaw * yaw_error;

        // Publicar comando de velocidad para ajustar el yaw
        geometry_msgs::msg::Twist cmd_vel_msg;
        cmd_vel_msg.angular.z = angular_z;
        cmd_vel_pub_->publish(cmd_vel_msg);
    }

    // Manejar la recepción del goal
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const WallFollow::Goal> goal) {
        RCLCPP_INFO(this->get_logger(), "Recibido goal de wall following.");
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    // Manejar la cancelación del goal
    rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleWallFollow> goal_handle) {
        RCLCPP_INFO(this->get_logger(), "Cancelando goal de wall following.");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    // Manejar la aceptación del goal
    void handle_accepted(const std::shared_ptr<GoalHandleWallFollow> goal_handle) {
        active_goal_ = goal_handle;
    }
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WallFollower>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
