import os
import yaml
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # 获取与拼接默认路径
    rm_navigation2_dir = get_package_share_directory(
        'rm_navigation2')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    rviz_config_dir = os.path.join(
        nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')

    # 创建 Launch 配置
    use_sim_time = launch.substitutions.LaunchConfiguration(
        'use_sim_time', default='false')
    map_yaml_path = launch.substitutions.LaunchConfiguration(
        'map', default=os.path.join(rm_navigation2_dir, 'maps', 'room_19floor.yaml'))
    nav2_param_path = launch.substitutions.LaunchConfiguration(
        'params_file', default=os.path.join(rm_navigation2_dir, 'config', 'nav2_params.yaml'))

    # 读取禁行范围文件中的节点配置
    keepout_config_path = os.path.join(
        rm_navigation2_dir, 'config', 'hole_keepout.yaml')
    with open(keepout_config_path, encoding='utf-8') as file:
        keepout_config = yaml.safe_load(file)

    # 分别提取两个节点的参数
    mask_server_params = keepout_config[
        'keepout_filter_mask_server']['ros__parameters']
    filter_info_params = keepout_config[
        'keepout_costmap_filter_info_server']['ros__parameters']

    # 默认使用开放 Mask
    open_mask_path = os.path.join(
        rm_navigation2_dir, 'maps', 'room_19floor_keepout_open.yaml')

    return launch.LaunchDescription([
        # 声明新的 Launch 参数
        launch.actions.DeclareLaunchArgument('use_sim_time', default_value=use_sim_time,
                                             description='Use simulation (Gazebo) clock if true'),
        launch.actions.DeclareLaunchArgument('map', default_value=map_yaml_path,
                                             description='Full path to map file to load'),
        launch.actions.DeclareLaunchArgument('params_file', default_value=nav2_param_path,
                                             description='Full path to param file to load'),

        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [nav2_bringup_dir, '/launch', '/bringup_launch.py']),
            # 使用 Launch 参数替换原有参数
            launch_arguments={
                'map': map_yaml_path,
                'use_sim_time': use_sim_time,
                'params_file': nav2_param_path}.items(),
        ),

        # 发布禁行区 Mask
        launch_ros.actions.Node(
            package='nav2_map_server',
            executable='map_server',
            name='keepout_filter_mask_server',
            parameters=[
                mask_server_params,
                {
                    'use_sim_time': use_sim_time,
                    'yaml_filename': open_mask_path,
                },
            ],
            output='screen',
        ),

        # 发布过滤器类型及 Mask 话题信息
        launch_ros.actions.Node(
            package='nav2_map_server',
            executable='costmap_filter_info_server',
            name='keepout_costmap_filter_info_server',
            parameters=[
                filter_info_params,
                {'use_sim_time': use_sim_time},
            ],
            output='screen',
        ),

        # 自动配置并激活上述两个生命周期节点
        launch_ros.actions.Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_keepout',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': [
                    'keepout_filter_mask_server',
                    'keepout_costmap_filter_info_server',
                ],
            }],
            output='screen',
        ),

        launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': use_sim_time}],
            output='log'),

        launch_ros.actions.Node(
            package='rm_navigation2',
            executable='map_clear',
            name='map_clear_node',
            parameters=[{'use_sim_time': use_sim_time}],
            output='log'),
    ])
