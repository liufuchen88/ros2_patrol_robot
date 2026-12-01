import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    
    urdf_package_path = get_package_share_directory('fishbot_description')
    default_xacro_path = os.path.join(urdf_package_path, 'urdf', 'fishbot/fishbot.urdf.xacro')
    default_gazebo_world_path = os.path.join(urdf_package_path, 'world', 'custom_room.world')
    
    action_declare_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name="model", default_value=str(default_xacro_path), description="加载的模型文件路径"
    )
    
    substitutions_command_res = launch.substitutions.Command(
        ['xacro ', launch.substitutions.LaunchConfiguration('model')])
    
    robot_description_value = launch_ros.parameter_descriptions.ParameterValue(substitutions_command_res, value_type=str)
    
    # 1. 启动 Robot State Publisher
    action_robot_state_publisher = launch_ros.actions.Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description_value, "use_sim_time": True}]
    )
    
    # 2. 启动 Gazebo
    action_launch_gazebo = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            [get_package_share_directory('gazebo_ros'), '/launch', '/gazebo.launch.py']
        ),
        launch_arguments=[('world', default_gazebo_world_path), ('verbose', 'true')]
    )
    
    # 3. 在 Gazebo 中生成机器人 (直接作为 Node，不要用 TimerAction)
    action_spawn_entity = launch_ros.actions.Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', '/robot_description', '-entity', 'fishbot'],
        output='screen',
    )
    
    # 4. 加载控制器 (使用官方 spawner 节点，不要用 ExecuteProcess)
    action_load_joint_state_controller = launch_ros.actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=["fishbot_joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen"
    )
    
    # action_load_effort_controller = launch_ros.actions.Node(
    #     package="controller_manager",
    #     executable="spawner",
    #     arguments=["fishbot_effort_controller", "--controller-manager", "/controller_manager"],
    #     output="screen"
    # )
    
    action_load_diff_drive_controller = launch_ros.actions.Node(
            package="controller_manager",
            executable="spawner",
            arguments=["fishbot_diff_drive_controller", "--controller-manager", "/controller_manager"],
            output="screen"
        )
    
    
    
    return launch.LaunchDescription([
        action_declare_arg_mode_path,
        action_robot_state_publisher,
        action_launch_gazebo,
        action_spawn_entity,
        
        # 5. 事件监听：实体生成后 -> 加载状态广播控制器
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=action_spawn_entity,
                on_exit=[action_load_joint_state_controller],
            )
        ),
        # 6. 事件监听：状态广播控制器加载后 -> 加载力矩控制器
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
               target_action=action_load_joint_state_controller,
               on_exit=[action_load_diff_drive_controller], 
            )
        ),
    ])