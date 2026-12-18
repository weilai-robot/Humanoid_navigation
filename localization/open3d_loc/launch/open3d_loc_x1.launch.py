"""
Open3D ICP 全局定位 — X1 【仿真】
默认: use_sim_time:=true, map:=mujoco_lab.pcd

真机请用: open3d_loc_x1_real.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _bool_arg(name, default, description):
    """Humble 下 bool 参数必须显式声明 value_type，否则节点收到字符串被拒。"""
    return DeclareLaunchArgument(
        name, default_value=default, description=description,
        choices=['true', 'false']
    )


def _str_arg(name, default, description):
    return DeclareLaunchArgument(name, default_value=default, description=description)


def generate_launch_description():
    open3d_loc_share = FindPackageShare('open3d_loc')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='仿真默认用 /clock；真机请用 open3d_loc_x1_real.launch.py'
    )
    loc_health_enable_arg = _bool_arg(
        'loc_health_enable', 'false',
        '定位健康状态机（/loc_status + 事件留证）；默认关闭 = 完全回到现状'
    )
    loc_recovery_enable_arg = _bool_arg(
        'loc_recovery_enable', 'false',
        '恢复梯子 master（R1/R2/R3/R4）；隐含要求 health 开启'
    )
    loc_debug_enable_arg = _bool_arg(
        'loc_debug_enable', 'false',
        '订阅 /loc/debug/corrupt_pose 注入定位偏差（仅演练用）'
    )
    # R1/R2 子开关：默认 true = 生产行为不变。仅演练 D5（单测 R3）时关掉，
    # 让梯子直接落到 R3；节点侧参数名为 loc_recovery_r1_enable /
    # loc_recovery_r2_enable（loc_health.hpp cfg_），此前 launch 未透传。
    loc_recovery_r1_enable_arg = _bool_arg(
        'loc_recovery_r1_enable', 'true',
        'R1 里程回滚开子开关（默认 true；仅 R3 演练时置 false）'
    )
    loc_recovery_r2_enable_arg = _bool_arg(
        'loc_recovery_r2_enable', 'true',
        'R2 重定位开子开关（默认 true；仅 R3 演练时置 false）'
    )
    loc_incident_dir_arg = _str_arg(
        'loc_incident_dir', '',
        '事件 JSON 目录；空 ⇒ $HOME/.ros/loc_incidents'
    )

    config_file = PathJoinSubstitution([
        open3d_loc_share,
        'config',
        'loc_param_x1.yaml'
    ])

    default_map_path = PathJoinSubstitution([
        open3d_loc_share,
        'maps',
        'mujoco_lab.pcd'
    ])
    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value=default_map_path,
        description='Path to the global map point cloud file (.pcd or .ply)'
    )
    map_file = LaunchConfiguration('map_file')

    static_tf_camera_init2odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_init2odom',
        arguments=['0', '0', '0', '0', '0', '0', '1', 'odom', 'camera_init']
    )

    static_tf_imulink2baselink = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imulink2baselink',
        arguments=['0', '0', '0', '0', '0', '0', '1', 'imu_link', 'base_link']
    )

    static_tf_base_center = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_center_broadcaster',
        arguments=['0', '0', '0', '0', '0', '0',
                   '1', 'base_link', 'motion_link']
    )

    global_localization_node = Node(
        package='open3d_loc',
        executable='global_localization_node',
        name='global_localization_node',
        output='screen',
        parameters=[
            config_file,
            {
                'path_map': map_file,
                # 【仿真专用覆盖】仿真地图为 identity 口径；真机图才是 roll-180 翻转
                # （真机侧继续用 yaml 的 180，勿动此行方向）。本覆盖必须存在：
                # 若沿用 yaml 的 180，upright gate 只放行 roll≈180 → ICP 被锁进镜像
                # 分支（对称房间 fitness 假高）→ 导航必错。seed 0 下 FPFH 全局初始
                # 化实测自动锁 identity 分支（fitness 0.976）。
                # 证据：docs/nav/改进TODO/P4-种子180改0对照实验-2026-10-21.md
                'initialpose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                'pcd_queue_maxsize': 10,
                'voxelsize_coarse': 0.2,
                'voxelsize_fine': 0.05,
                'threshold_fitness': 0.75,
                'threshold_fitness_init': 0.85,
                'max_init_roll_deg': 30.0,
                'max_init_pitch_deg': 30.0,
                'max_init_retries': 20,
                'loc_frequence': 2.5,
                'save_scan': False,
                'hidden_removal': False,
                'maxpoints_source': 80000,
                'maxpoints_target': 400000,
                'filter_odom2map': False,
                'kalman_processVar2': 0.001,
                'kalman_estimatedMeasVar2': 0.02,
                'confidence_loc_th': 0.7,
                'dis_updatemap': 3.5,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                # 定位健康/恢复/注错（默认全关；Step 6 演练时按需打开）
                'loc_health_enable': ParameterValue(
                    LaunchConfiguration('loc_health_enable'), value_type=bool),
                'loc_recovery_enable': ParameterValue(
                    LaunchConfiguration('loc_recovery_enable'), value_type=bool),
                'loc_debug_enable': ParameterValue(
                    LaunchConfiguration('loc_debug_enable'), value_type=bool),
                'loc_recovery_r1_enable': ParameterValue(
                    LaunchConfiguration('loc_recovery_r1_enable'), value_type=bool),
                'loc_recovery_r2_enable': ParameterValue(
                    LaunchConfiguration('loc_recovery_r2_enable'), value_type=bool),
                'loc_incident_dir': ParameterValue(
                    LaunchConfiguration('loc_incident_dir'), value_type=str),
            }
        ]
    )

    pointcloud_transformer_node = Node(
        package='open3d_loc',
        executable='pointcloud_transformer_node',
        name='pointcloud_transformer_node',
        output='screen',
        parameters=[{
            'input_topic': '/cloud_registered_body_1',
            'output_topic': '/cloud_registered_map',
            'global_map_topic': '/global_map',
            'source_frame': 'base_link',
            'target_frame': 'map',
            'voxel_leaf_size': 0.1,
            'map_voxel_leaf_size': 0.2,
            'max_global_points': 1000000,
            'map_publish_frequency': 1.0,
            'enable_global_map': True,
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )

    return LaunchDescription([
        use_sim_time_arg,
        map_file_arg,
        loc_health_enable_arg,
        loc_recovery_enable_arg,
        loc_debug_enable_arg,
        loc_recovery_r1_enable_arg,
        loc_recovery_r2_enable_arg,
        loc_incident_dir_arg,
        # static_tf_camera_init2odom,
        # static_tf_imulink2baselink,
        static_tf_base_center,
        global_localization_node,
        # pointcloud_transformer_node
    ])
