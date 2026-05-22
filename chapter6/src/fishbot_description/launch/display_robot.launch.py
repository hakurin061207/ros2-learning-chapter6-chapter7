import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():
    #获取默认的urdf路经,目前已改为xacro路径
    urdf_pkg_path = get_package_share_directory('fishbot_description')
    #default_urdf_path = os.path.join(urdf_pkg_path,'urdf','first_robot.xacro')
    default_urdf_path = os.path.join(urdf_pkg_path, 'urdf', 'fishbot', 'fishbot.urdf.xacro')
    default_rviz_config_path = os.path.join(urdf_pkg_path,'config','display_robot_model.rviz')
    #声明urdf目录的参数
    action_decalre_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name='model',default_value=str(default_urdf_path),description='加载的模型文件路径'
    )
    '''
    这里填了一个default value 意思是你终端输入如果ros2 launch fishbot_description display_robot.launch.py
    没有传参数，默认使用firstbot，但传了参数 ros2 launch fishbot_description display_robot.launch.py model:=/home/hakurin/ros2_learning_real/chapter6/src/fishbot_description/urdf/fishbot/fishbot.urdf.xacro
    打开rviz后再保存，就会打开fishbot了,但这个操作不是永久的，关掉终端后就没用了
    '''
    #通过文件路经，获取内容，并转换为参数值对象，以供传入robot_state_publisher
    substitutions_command_result=launch.substitutions.Command(['xacro ',launch.substitutions.LaunchConfiguration('model')])
    robot_description_value=launch_ros.parameter_descriptions.ParameterValue(substitutions_command_result,value_type=str)
    action_robot_state_publisher = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description':robot_description_value}]
    )
    action_joint_state_publisher = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
    )
    action_rviz_node = launch_ros.actions.Node(#这里也可选择用command启动
        package='rviz2',
        executable='rviz2',
        arguments=['-d',default_rviz_config_path]#相当于ros2 run rviz2 rviz2 -d default_rivz_config_path
    )
    return launch.LaunchDescription([
        action_decalre_arg_mode_path,
        action_robot_state_publisher,
        action_joint_state_publisher,
        action_rviz_node
    ])

