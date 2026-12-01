import os
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # ==========================================
    # 1. 获取与拼接默认路径
    # ==========================================
    # 获取 fishbot_navigation2 包的安装路径
    fishbot_navigation2_dir = get_package_share_directory('fishbot_navigation2')
    
    # 获取官方 nav2_bringup 包的安装路径 (这是 Nav2 启动的大本营)
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    # 拼接 RViz2 的默认配置文件路径 (使用 nav2 官方的视角配置)
    rviz_config_dir = os.path.join(
        nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')

    # ==========================================
    # 2. 创建 Launch 配置 (动态参数)
    # ==========================================
    # 定义一个启动参数 use_sim_time，默认值为 'true' (使用仿真时间)
    use_sim_time = launch.substitutions.LaunchConfiguration(
        'use_sim_time', default='true')
    
    # 定义地图文件路径参数，默认指向我们自己包里的 room.yaml
    map_yaml_path = launch.substitutions.LaunchConfiguration(
        'map', default=os.path.join(fishbot_navigation2_dir, 'maps', 'room.yaml'))
    
    # 定义 Nav2 参数文件路径参数，默认指向我们自己包里的 nav2_params.yaml
    nav2_param_path = launch.substitutions.LaunchConfiguration(
        'params_file', default=os.path.join(fishbot_navigation2_dir, 'config', 'nav2_params.yaml'))

    # ==========================================
    # 3. 返回 Launch 描述 (启动逻辑)
    # ==========================================
    return launch.LaunchDescription([
        # 声明上面定义的三个 Launch 参数，以便用户可以在命令行覆盖它们
        launch.actions.DeclareLaunchArgument(
            'use_sim_time', default_value=use_sim_time,
            description='Use simulation (Gazebo) clock if true'),
        launch.actions.DeclareLaunchArgument(
            'map', default_value=map_yaml_path,
            description='Full path to map file to load'),
        launch.actions.DeclareLaunchArgument(
            'params_file', default_value=nav2_param_path,
            description='Full path to param file to load'),

        # 包含并启动官方的 nav2_bringup 的 bringup_launch.py
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [nav2_bringup_dir, '/launch', '/bringup_launch.py']),
            # 将我们上面定义的参数，传递给官方的 bringup_launch.py
            launch_arguments={
                'map': map_yaml_path,
                'use_sim_time': use_sim_time,
                'params_file': nav2_param_path
            }.items(),
        ),

        # 启动 RViz2 可视化工具
        launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            # 使用指定的 rviz 配置文件启动 (-d 参数)
            arguments=['-d', rviz_config_dir],
            # 同样设置 RViz 使用仿真时间
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'),
    ])