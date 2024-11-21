cmake_minimum_required(VERSION 3.8)
project(cirtesu_guidance_captain)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(bluerov_mav2ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED) 
find_package(tf2_geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(cirtesu_msg REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)


include_directories(include)
include_directories(config)


# Compilar el código en C++
add_library(path_generator src/path_generator.cpp)

# Instalar archivos de lanzamiento
install(DIRECTORY launch/
        DESTINATION share/${PROJECT_NAME}/launch)
# Instalar archivos de configuracion
install(DIRECTORY config/
        DESTINATION share/${PROJECT_NAME}/config)


add_executable(guidance src/guidance.cpp src/path_generator.cpp)
add_executable(follow_path src/follow_path.cpp)
add_executable(stabilize src/stabilize.cpp)
add_executable(wall_follower src/wall_follower.cpp)
add_executable(point_cloud_filtered src/point_cloud_filtered.cpp)
add_executable(distance_traveled src/distance_traveled.cpp)


target_link_libraries(guidance)
target_link_libraries(follow_path)
target_link_libraries(stabilize)
target_link_libraries(wall_follower)
target_link_libraries(point_cloud_filtered)
target_link_libraries(distance_traveled)

ament_target_dependencies(guidance rclcpp std_msgs geometry_msgs bluerov_mav2ros nav_msgs tf2 cirtesu_msg std_srvs rclcpp_action)
ament_target_dependencies(path_generator rclcpp geometry_msgs nav_msgs tf2)
ament_target_dependencies(wall_follower visualization_msgs sensor_msgs pcl_conversions pcl_msgs rclcpp rclcpp_action std_msgs geometry_msgs nav_msgs tf2 cirtesu_msg tf2_ros tf2_geometry_msgs)
ament_target_dependencies(point_cloud_filtered sensor_msgs pcl_conversions pcl_msgs rclcpp)
ament_target_dependencies(distance_traveled sensor_msgs rclcpp rclcpp_action std_msgs geometry_msgs nav_msgs tf2 cirtesu_msg tf2_ros tf2_geometry_msgs)
ament_target_dependencies(follow_path rclcpp rclcpp_action std_msgs geometry_msgs nav_msgs tf2 cirtesu_msg tf2_ros tf2_geometry_msgs)
ament_target_dependencies(stabilize rclcpp rclcpp_action std_msgs geometry_msgs cirtesu_msg sensor_msgs tf2)


# Instalación del ejecutable
install(TARGETS guidance follow_path stabilize wall_follower point_cloud_filtered distance_traveled DESTINATION lib/${PROJECT_NAME})

ament_package()
