#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/passthrough.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <memory>

class PointCloudFilterNode : public rclcpp::Node {
public:
    PointCloudFilterNode() : Node("point_cloud_filter_node"), ping2_left(0.0), ping2_right(0.0) {
        // Suscribirse a los tópicos de LaserScan
        ping2_left_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/bluerov/ping2_left", 10, std::bind(&PointCloudFilterNode::ping2_leftCallback, this, std::placeholders::_1));
        ping2_right_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/bluerov/ping2_right", 10, std::bind(&PointCloudFilterNode::ping2_rightCallback, this, std::placeholders::_1));
        
        rclcpp::QoS qos = rclcpp::SensorDataQoS(); 
        point_cloud_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/points", qos,
            std::bind(&PointCloudFilterNode::point_cloud_callback, this, std::placeholders::_1)
        );
        // Publicador para la nube de puntos filtrada
        filtered_cloud_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/filtered_points", rclcpp::SensorDataQoS());


        RCLCPP_INFO(this->get_logger(), "Point Cloud Filter Node initialized.");
    }

private:
    void ping2_leftCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        if (!msg->ranges.empty()) {
            ping2_left = msg->ranges[0];
        } else {
            RCLCPP_ERROR(this->get_logger(), "No ranges available in LaserScan message (left).");
        }
    }

    void ping2_rightCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        if (!msg->ranges.empty()) {
            ping2_right = msg->ranges[0];
        } else {
            RCLCPP_ERROR(this->get_logger(), "No ranges available in LaserScan message (right).");
        }
    }

    void point_cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        // Calcular el promedio de los láseres
        float ping2_avg = (ping2_left + ping2_right) / 2.0;
        RCLCPP_INFO(this->get_logger(), "LaserScan promedio: %f", ping2_avg);

        // Convertir la nube de puntos a PCL (con color)
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>());
        pcl::fromROSMsg(*msg, *cloud);

        // Filtrar la nube de puntos por distancia usando un filtro Passthrough
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZRGB>());
        pcl::PassThrough<pcl::PointXYZRGB> pass;
        pass.setInputCloud(cloud);
        pass.setFilterFieldName("z");  // Filtrar en el eje z
        pass.setFilterLimits(0.0, ping2_avg);
        pass.filter(*filtered_cloud);

        // Convertir la nube de puntos filtrada de vuelta a PointCloud2
        sensor_msgs::msg::PointCloud2 output_msg;
        pcl::toROSMsg(*filtered_cloud, output_msg);
        output_msg.header = msg->header;

        // Publicar la nube de puntos filtrada
        filtered_cloud_publisher_->publish(output_msg);
    }

    // Suscriptores
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr ping2_left_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr ping2_right_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_subscriber_;

    // Publicador
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_cloud_publisher_;

    // Variables para almacenar los valores de los láseres
    float ping2_left;
    float ping2_right;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PointCloudFilterNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
