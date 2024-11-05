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

# Generar los archivos de servicio
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/Mode.srv"
  "srv/PathReq.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

# Compilar el código en C
add_executable(guidance src/guidance.cpp )
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

target_link_libraries(guidance "${cpp_typesupport_target}")

ament_target_dependencies(guidance rclcpp std_msgs geometry_msgs)


# Instalación del ejecutable
install(TARGETS guidance
  DESTINATION lib/${PROJECT_NAME})

ament_package()
