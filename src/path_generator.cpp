#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <cmath> 
#include <tf2/LinearMath/Quaternion.h>

nav_msgs::msg::Path generate_linear_path(double x_start, double y_start, double z_start, 
                                         double x_end, double y_end, double z_end, int num_points, double yaw, bool forward) {
    nav_msgs::msg::Path path_msg;
    path_msg.header.frame_id = "world_ned";
    path_msg.header.stamp = rclcpp::Clock().now();
    double dx = x_end - x_start;
    double dy = y_end - y_start;
    // if the srv req is to navigate fordward compute the yaw
    if (forward){
        yaw = std::atan2(dy, dx); // Esto da el ángulo en el plano XY
        }

    for (int i = 0; i <= num_points; ++i) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "map";
        
        // Interpolación lineal de x, y y z
        pose.pose.position.x = x_start + (x_end - x_start) * i / num_points;
        pose.pose.position.y = y_start + (y_end - y_start) * i / num_points;
        pose.pose.position.z = z_start + (z_end - z_start) * i / num_points;
        
        // Calcular la orientación en cuaterniones
        tf2::Quaternion quaternion;
        quaternion.setEuler(0, 0, yaw); // Solo yaw (rotación alrededor del eje Z)
        pose.pose.orientation.x = quaternion.x();
        pose.pose.orientation.y = quaternion.y();
        pose.pose.orientation.z = quaternion.z();
        pose.pose.orientation.w = quaternion.w();

        path_msg.poses.push_back(pose);
    }

    return path_msg;
}
