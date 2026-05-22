import launch
import launch_ros
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():    
    autopatrol_robot_pkg_path = get_package_share_directory('autopatrol_robot') 
    autopatrol_robot_default_yaml_path = os.path.join(autopatrol_robot_pkg_path,'config','patrol_config.yaml')
    
    # 1️⃣ 声明参数    
    declare_point_yaml = DeclareLaunchArgument(
        name='point_yaml',
        default_value=autopatrol_robot_default_yaml_path    
    )    
    
    # 2️⃣ 获取参数
    point_yaml = LaunchConfiguration('point_yaml')
    
    # 4️⃣ 节点    
    patrol_node = Node(        
        package='autopatrol_robot',        
        executable='patrol_node',
        output='screen',
        parameters=[point_yaml],        
        
    )    
    speaker_node = Node(
        package='autopatrol_robot',        
        executable='speaker',
        output='screen',
    )
    return LaunchDescription([   
        declare_point_yaml,     
        patrol_node,
        speaker_node
    ])