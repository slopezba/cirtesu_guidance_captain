import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os
from launch_ros.actions import Node, PushRosNamespace

def generate_launch_description():
    namespace = 'bluerov/pilot'
    config_follow_path = os.path.join(
        get_package_share_directory('cirtesu_guidance_captain'),
        'config',
        'follow_path_params.yaml'
    )
    return LaunchDescription([
        PushRosNamespace(namespace),
        # Nodo 1
        Node(
            package='cirtesu_guidance_captain',  # Paquete donde se encuentra el nodo
            executable='guidance',  # El ejecutable del nodo
            name='guidance',  # Nombre del nodo
            output='screen',  # Mostrar salida en consola
            #parameters=[{'param_1': 'value1', 'param_2': 'value2'}],  # Parámetros para el nodo
            #remappings=[('/old_topic', '/new_topic')]  # Mapeo de tópicos si es necesario
        ),
        
        # Nodo 2
        Node(
            package='cirtesu_guidance_captain',  # Paquete donde se encuentra el nodo
            executable='follow_path',  # El ejecutable del nodo
            name='follow_path_action_server',  # Nombre del nodo
            output='screen',  # Mostrar salida en consola
            parameters=[config_follow_path]
            #parameters=[{'param_1': 'value1', 'param_2': 'value2'}],  # Parámetros para el nodo
            #remappings=[('/old_topic', '/new_topic')]  # Mapeo de tópicos si es necesario
        )

    ])
