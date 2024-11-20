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
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/passthrough.h>
#include "cirtesu_msg/action/wall_follow.hpp"
#include <visualization_msgs/msg/marker.hpp>
#include "cirtesu_msg/action/distance_traveled.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include "sensor_msgs/msg/laser_scan.hpp"


class WallFollower : public rclcpp::Node {
public:
    using WallFollow = cirtesu_msg::action::WallFollow;
    using GoalHandleWallFollow = rclcpp_action::ServerGoalHandle<WallFollow>;

    using DistanceTraveled = cirtesu_msg::action::DistanceTraveled; 
    using GoalHandleDistanceTraveled = rclcpp_action::ClientGoalHandle<DistanceTraveled>;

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
        rclcpp::QoS qos = rclcpp::SensorDataQoS(); 
        point_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/points", qos,
            std::bind(&WallFollower::point_cloud_callback, this, std::placeholders::_1)
        );

        // Publicador de velocidad
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/bluerov/cmd_vel", 10);

        //publicar marker
        marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/wall_follower/plane_marker", 10);
        // suscripcion action client
        action_client_ = rclcpp_action::create_client<DistanceTraveled>(this, "/distance_traveled");
        // Subscripcion topico odometria
        odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>("/bluerov/navigator/odometry", 10,
            std::bind(&WallFollower::odom_callback, this, std::placeholders::_1)
        );
        // Suscribirse al tópico de LaserScan
        ping2_left_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/bluerov/ping2_left", 10, std::bind(&WallFollower::ping2_leftCallback, this, std::placeholders::_1));
        // Suscribirse al tópico de LaserScan
        ping2_right_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/bluerov/ping2_right", 10, std::bind(&WallFollower::ping2_rightCallback, this, std::placeholders::_1));
        
    }

private:
    rclcpp_action::Server<WallFollow>::SharedPtr action_server_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    std::shared_ptr<GoalHandleWallFollow> active_goal_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
    rclcpp_action::Client<DistanceTraveled>::SharedPtr action_client_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr ping2_left_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr ping2_right_subscription_;

    bool aligned= false;
    double vertical_range_= 0.5;
    double angular_z = 0;
    double linear_x = 0;
    double linear_y = 0;
    double linear_z = 0; 
    double yaw_error = 0;
    double kp_sonar = 0.2; 
    float signed_yaw_error = 0;
    double distance_to_plane = 1.0;
    // Control proporcional para ajustar el yaw
    double Kp_yaw = -0.2;
    double Kp_distance = 0.5;
    double kp_z = 0.5;
    double pos_z = 0.0;
    double z_setpoint= 0.0;
    bool set_point_flag = false;
    float ping2_left;
    float ping2_right;
    float ping2_avg;

    // Ejecutar la inspección completa 
    void execute(const std::shared_ptr<GoalHandleWallFollow> goal_handle) {
        const auto goal = goal_handle->get_goal();
        double inspect_h= goal->inspect_h;
        double inspect_v= goal->inspect_v;
        double inspect_d= goal->inspect_d;
        bool call;
        bool distance_t;
        // crear la variable de velocidad
        geometry_msgs::msg::Twist cmd_vel_msg;
        int vueltas = (inspect_v/vertical_range_)+1;

        // Crear el objetivo
        auto goal_msg = DistanceTraveled::Goal();
        goal_msg.distance = inspect_h;  // Configura los campos del mensaje de objetivo

        for (int i = 0; i <= vueltas; i++) {
            call=true;
            distance_t =false;
            RCLCPP_INFO(this->get_logger(), "vuelta= %i, z_setpoint= %f", i, z_setpoint);
            while (!distance_t) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                if(aligned && call){
                    // Enviar el objetivo de forma asíncrona
                    auto send_goal_options = rclcpp_action::Client<DistanceTraveled>::SendGoalOptions();
                    send_goal_options.result_callback = [this,&distance_t](const GoalHandleDistanceTraveled::WrappedResult & result) {
                        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
                            RCLCPP_INFO(this->get_logger(), "Acción completada exitosamente.");
                            distance_t = true;
                        } else {
                            RCLCPP_ERROR(this->get_logger(), "Acción fallida o cancelada.");
                            distance_t = true;
                        }
                    };
                    action_client_->async_send_goal(goal_msg, send_goal_options);
                    RCLCPP_INFO(this->get_logger(), "Enviando objetivo a la acción /distance_traveled");
                    call=false;
                }

                // calcular distancia con el sonar
                ping2_avg = (ping2_left + ping2_right) / 2.0;
                // calcular error de orientación por sonar y controlador
                float ping2_error = ping2_left - ping2_right;
                // calcular promedio de yaw error

                angular_z = Kp_yaw * signed_yaw_error + kp_sonar * ping2_error;
                linear_x = Kp_distance * ((distance_to_plane + ping2_avg)/2.0 - inspect_d);  // Velocidad lineal


                linear_z = kp_z * (pos_z - z_setpoint) ; //calcular el controlador de altura
                double adap_y = 0.2 * (1 - std::clamp(abs(angular_z), 0.0, 0.2) / 0.2);
                if (i % 2 ==0){linear_y = 0.2 + adap_y;} // calcular velocidad en y
                else{linear_y = -0.2 - adap_y;}

                //limitar las velocidades de -1 a 1
                linear_x = std::clamp(linear_x, -1.0, 1.0);
                linear_y = std::clamp(linear_y, -0.4, 0.4);
                linear_z = std::clamp(linear_z, -1.0, 1.0);
                angular_z = std::clamp((angular_z), -1.0, 1.0);

                cmd_vel_msg.angular.z = angular_z;
                cmd_vel_msg.linear.x = linear_x;
                cmd_vel_msg.linear.y = linear_y;
                cmd_vel_msg.linear.z = linear_z;

                // Feedback de los errores
                auto feedback = std::make_shared<WallFollow::Feedback>();
                feedback->yaw_error = signed_yaw_error;
                feedback->distance_error = (distance_to_plane + ping2_avg)/2.0 - inspect_d;
                feedback->yaw_sonar_error = ping2_error;
                feedback->z_error = (pos_z - z_setpoint);
                active_goal_->publish_feedback(feedback);
                
                cmd_vel_pub_->publish(cmd_vel_msg);
            }
            z_setpoint = z_setpoint + vertical_range_;
        }
        auto result = std::make_shared<WallFollow::Result>();
        result->success = true;  // Indica que la acción fue exitosa

        // Marcar la acción como completada
        goal_handle->succeed(result);

        RCLCPP_INFO(this->get_logger(), "Acción completada con éxito.");
        }
    
    void ping2_leftCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        // Verificar que hay al menos un valor en el vector ranges
        if (!msg->ranges.empty())
        {
            // Obtener el único rango disponible
            ping2_left = msg->ranges[0];
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "No ranges available in LaserScan message.");
        }
    }
    void ping2_rightCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        // Verificar que hay al menos un valor en el vector ranges
        if (!msg->ranges.empty())
        {
            // Obtener el único rango disponible
            ping2_right = msg->ranges[0];
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "No ranges available in LaserScan message.");
        }
    }
    void point_cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        if (!active_goal_) return;

        // Convertir la nube de puntos a PCL
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);

        // Filtrar la nube de puntos por distancia usando un filtro Passthrough
        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(cloud);
        pass.setFilterFieldName("z");  // Filtrar en el eje z (distancia desde el origen)
        pass.setFilterLimits(0.0, ping2_avg + 0.2);  // max_distance es un parámetro configurable
        pass.filter(*filtered_cloud);

        // Si la nube filtrada está vacía, no hay nada que segmentar
        if (filtered_cloud->empty()) {
            RCLCPP_WARN(this->get_logger(), "La nube de puntos filtrada está vacía. No se encontró un plano cercano.");
            return;
        }

        // Segmentar plano con RANSAC para encontrar la pared
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::SACSegmentation<pcl::PointXYZ> seg;
        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.5);  // Ajusta según el ruido y la distancia

        seg.setInputCloud(filtered_cloud);
        seg.segment(*inliers, *coefficients);

        if (inliers->indices.empty()) {
            RCLCPP_WARN(this->get_logger(), "No se encontró ninguna pared.");
            return;
        }

        // Coeficientes del plano detectado
        double a = coefficients->values[0];
        double b = coefficients->values[1];
        double c = coefficients->values[2];
        double d = coefficients->values[3];

        // RCLCPP_INFO(this->get_logger(), "Plane coefficients: a=%f, b=%f, c=%f, d=%f", a, b, c, d);
        publish_plane_as_marker(coefficients, marker_pub_, "bluerov/zed_camera_link", 1.5);

        if (abs(b) < (abs(a)+.3) && abs(b) < abs(c)) {
            // std::cout << "El plano es aproximadamente vertical." << std::endl;
            // Calcular el error de yaw
            tf2::Vector3 normal(a, b, c);;
            tf2::Vector3 forward(0.0, 0.0, 1.0);  // Eje z como referencia
            yaw_error = normal.angle(forward);

            // Producto cruzado para determinar el signo
            tf2::Vector3 cross_product = normal.cross(forward);
            double sign = (cross_product.y() >= 0) ? 1.0 : -1.0;

            // Ángulo firmado
            signed_yaw_error = sign * yaw_error;

            distance_to_plane = calculate_distance_to_plane(coefficients);

            // RCLCPP_INFO(this->get_logger(), "Distance to plane= %f ", distance_to_plane);
            
            //revisar si esta alineado en la posicion inicial
            if (abs(distance_to_plane - 1.0)< 0.25 && yaw_error < .20){
                aligned= true;
                // std::cout << "Robot alinieado con la pared" << std::endl;
            }

        }else{
            std::cout << "El plano no es aproximadamente vertical." << std::endl;
            if(distance_to_plane < 1.0){
                std::cout << "Acercandome un poco ..." << std::endl;
                angular_z=0;
                linear_x=0.1;
            }else{
                std::cout << "Alejandome y girando un poco ..." << std::endl;
                angular_z= 0.05;
                linear_x=-0.1;
            }
        }
    }
    // Callback de odometria
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        pos_z = msg->pose.pose.position.z;
        if (active_goal_ && set_point_flag) {
            z_setpoint = msg->pose.pose.position.z;
            set_point_flag = false;
        };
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
        set_point_flag = true;
        std::thread([this, goal_handle]() {
            this->execute(goal_handle);
        }).detach();
    }

    // Calcular la distancia de la cámara al plano
    double calculate_distance_to_plane(const pcl::ModelCoefficients::Ptr &coefficients) {
        // Coeficientes del plano
        double a = coefficients->values[0];
        double b = coefficients->values[1];
        double c = coefficients->values[2];
        double d = coefficients->values[3];

        // Calcular la distancia de la cámara al plano
        double distance = std::abs(d) / std::sqrt(a * a + b * b + c * c);

        // RCLCPP_INFO(rclcpp::get_logger("WallFollower"), "Distance from camera to plane: %f", distance);
        return distance;
    }

    void publish_plane_as_marker(
        const pcl::ModelCoefficients::Ptr &coefficients,
        const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr &marker_pub,
        const std::string &frame_id = "bluerov/zed_camera_link",
        float plane_size = 2.0) {

        // Coeficientes del plano
        double a = coefficients->values[0];
        double b = coefficients->values[1];
        double c = coefficients->values[2];
        double d = coefficients->values[3];

        // Crear un marcador para el plano
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = frame_id;
        marker.header.stamp = rclcpp::Clock().now();
        marker.ns = "wall_follower";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.scale.x = 1.0;
        marker.scale.y = 1.0;
        marker.scale.z = 1.0;
        marker.color.a = 0.5;
        marker.color.r = 0.0;
        marker.color.g = 1.0;
        marker.color.b = 0.0;

        // Definir los puntos del plano
        geometry_msgs::msg::Point p1, p2, p3, p4;
        p1.x = -plane_size; p1.y = -plane_size; p1.z = -(a * p1.x + b * p1.y + d) / c;
        p2.x = plane_size;  p2.y = -plane_size; p2.z = -(a * p2.x + b * p2.y + d) / c;
        p3.x = -plane_size; p3.y = plane_size;  p3.z = -(a * p3.x + b * p3.y + d) / c;
        p4.x = plane_size;  p4.y = plane_size;  p4.z = -(a * p4.x + b * p4.y + d) / c;

        // RCLCPP_INFO(this->get_logger(), "Point p1: x=%f, y=%f, z=%f", p1.x, p1.y, p1.z);
        // RCLCPP_INFO(this->get_logger(), "Point p2: x=%f, y=%f, z=%f", p2.x, p2.y, p2.z);
        // RCLCPP_INFO(this->get_logger(), "Point p3: x=%f, y=%f, z=%f", p3.x, p3.y, p3.z);
        // RCLCPP_INFO(this->get_logger(), "Point p4: x=%f, y=%f, z=%f", p4.x, p4.y, p4.z);

        // Crear triángulos para representar el plano
        marker.points.push_back(p1);
        marker.points.push_back(p2);
        marker.points.push_back(p3);
        marker.points.push_back(p2);
        marker.points.push_back(p4);
        marker.points.push_back(p3);

        // Publicar el marcador
        marker_pub->publish(marker);
    }

};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WallFollower>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
