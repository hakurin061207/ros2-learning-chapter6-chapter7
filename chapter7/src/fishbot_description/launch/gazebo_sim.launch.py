import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    #获取功能包share路径
    urdf_pkg_path = get_package_share_directory('fishbot_description')
    default_xacro_path = os.path.join(urdf_pkg_path, 'urdf', 'fishbot', 'fishbot.urdf.xacro')
    default_gazebo_world_path = os.path.join(urdf_pkg_path,'world','custom_room.world')

    action_decalre_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name='model',default_value=str(default_xacro_path),description='加载的模型文件路径'
    )
    #通过文件路经，获取内容，并转换为参数值对象，以供传入robot_state_publisher
    substitutions_command_result=launch.substitutions.Command(['xacro ',launch.substitutions.LaunchConfiguration('model')])
    robot_description_value=launch_ros.parameter_descriptions.ParameterValue(substitutions_command_result,value_type=str)
    action_robot_state_publisher = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description':robot_description_value, 'use_sim_time': True}] 
    )
    '''
     action_robot_state_publisher：广播图纸的“大喇叭”

你对 parameters=[{'robot_description': robot_description_value}] 感到不解，非常正常。我们把这层“洋葱”剥开来看：

它的职责是什么？ robot_state_publisher 是 ROS 2 里的一个核心节点，它的唯一工作就是拿着机器人的模型（URDF/Xacro），计算出机器人各个关节的位置，然后向全网广播。

为什么要传参数？ 这个节点本身是个空壳，你必须把**“机器人的完整模型内容”**喂给它。

为什么是字典格式 [{'键': 值}]？ 在 ROS 2 的 Python Launch 文件中，给节点传参数的死规定就是使用列表包着字典的格式。

'robot_description' 是这个节点规定死要读取的参数名字（键）。

robot_description_value 则是你前面用 Command 执行 xacro 命令后，解析出来的一长串 XML 纯文本字符串（值）。

大白话总结： 你在这里通过参数，把 Xacro 文件翻译成了纯文本图纸，硬塞给了 robot_state_publisher。它拿到图纸后，就会在 ROS 2 系统里创建一个名为 /robot_description 的话题（Topic），开始循环向外广播这份图纸。
    '''
    action_launch_gazebo = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            [get_package_share_directory('gazebo_ros'),'/launch','/gazebo.launch.py']
        ),
        launch_arguments=[('world',default_gazebo_world_path),('verbose','true')]
    )
    action_spawn_entity = launch_ros.actions.Node(
        package = 'gazebo_ros',
        executable= 'spawn_entity.py',
        arguments=['-topic','/robot_description','-entity','fishbot'] 
    )
    
    '''
    逻辑拆解：

-topic /robot_description：这是告诉打印机，“去哪里找图纸？” 答案是去听刚才 robot_state_publisher 广播的 /robot_description 话题。

-entity fishbot：这是告诉打印机，“打印出来的东西叫什么名字？” 答案是在 Gazebo 世界里给它起名叫 fishbot。
    '''
    action_load_joint_state_controller = launch.actions.ExecuteProcess(
        cmd='ros2 control load_controller fishbot_joint_state_broadcaster --set-state active'.split(' '),
        output='screen'
    )
    # action_load_joint_effort_controller = launch.actions.ExecuteProcess(
    #     cmd='ros2 control load_controller fishbot_effort_controller --set-state active'.split(' '),
    #     output='screen'
    # )  
    action_load_diff_driver_effort_controller = launch.actions.ExecuteProcess(
        cmd='ros2 control load_controller fishbot_diff_drive_controller --set-state active'.split(' '),
        output='screen'
    )  
    return launch.LaunchDescription([
        action_decalre_arg_mode_path,
        action_robot_state_publisher,
        action_launch_gazebo,
        action_spawn_entity,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=action_spawn_entity,
                on_exit=[action_load_joint_state_controller]
            )
        ),
        # launch.actions.RegisterEventHandler(
        #     event_handler=launch.event_handlers.OnProcessExit(
        #         target_action=action_load_joint_state_controller,
        #         on_exit=[action_load_joint_effort_controller]
        #     )
        # ),
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=action_load_joint_state_controller,
                on_exit=[action_load_diff_driver_effort_controller]
            )
        ),        
    ])

