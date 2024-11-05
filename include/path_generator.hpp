// path_generator.hpp
#ifndef PATH_GENERATOR_HPP
#define PATH_GENERATOR_HPP

#include <nav_msgs/msg/path.hpp>

// Declaración de la función
nav_msgs::msg::Path generate_linear_path(double x_start, double y_start, double z_start, 
                                         double x_end, double y_end, double z_end, int num_points, double yaw, bool forward);

#endif // PATH_GENERATOR_HPP
