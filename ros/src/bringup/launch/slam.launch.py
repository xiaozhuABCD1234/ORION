"""启动 Mid-360 建图和可选的导航组件。"""

import glob
import os
import tempfile

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import (AnyLaunchDescriptionSource,
                                             PythonLaunchDescriptionSource)
from launch.substitutions import (EqualsSubstitution, IfElseSubstitution, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

OCTOMAP_OVERRIDABLE = {
    'resolution': ('resolution', float),
    'max_range': ('sensor_model.max_range', float),
}


def _has_package(name):
    try:
        get_package_prefix(name)
        return True
    except Exception:
        return False


def _octomap_preload():
    """返回可用的 liboctomap 路径;不同发行版/架构版本号不同,不能写死。"""
    for pattern in ('/usr/lib/*-linux-gnu/liboctomap.so.*',
                    '/usr/lib/liboctomap.so.*',
                    '/usr/local/lib/liboctomap.so.*'):
        for path in sorted(glob.glob(pattern)):
            if os.path.isfile(path):
                return path
    return ''


def _prepare_rviz_config(template_path, fixed_frame, drop_octomap_plugin, use_nav2_costmap):
    """按当前环境生成 rviz 配置,返回临时文件路径。

    1) Fixed Frame 在 backend 开/关时分别是 map/camera_init,复制一份替换,
       不改模板(避免污染仓库);
    2) 没装 octomap_rviz_plugins 时删掉对应 display,其余显示照常。
    """
    with open(template_path, encoding='utf-8') as f:
        lines = f.readlines()

    out = []
    skip_display = False
    for line in lines:
        stripped = line.strip()
        if skip_display:
            # display 块以 "- Class:" 开头,遇到下一个 "- Class:" 或顶层键结束
            if stripped.startswith('- Class:') or (
                    stripped and not line.startswith(' ' * 6)):
                skip_display = False
            else:
                continue
        if drop_octomap_plugin and stripped == '- Class: octomap_rviz_plugins/OccupancyGrid':
            skip_display = True
            continue
        if stripped.startswith('Fixed Frame:'):
            out.append(f'    Fixed Frame: {fixed_frame}\n')
            continue
        if not use_nav2_costmap and stripped == 'Value: /local_costmap/costmap':
            line = line.replace('/local_costmap/costmap', '/costmap_2d/grid')
        out.append(line)

    # 用确定性文件名,避免每次启动都在 /tmp 里堆一份(同一模板+世界系只保留一份)。
    import hashlib
    digest = hashlib.md5((''.join(out)).encode('utf-8')).hexdigest()[:10]
    path = os.path.join(tempfile.gettempdir(), f'mid360_rviz_{digest}.rviz')
    with open(path, 'w', encoding='utf-8') as handle:
        handle.writelines(out)
    return path


def generate_launch_description():
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='启动 rviz2(单窗口:octomap 体素 + LIO 点云 + 2D 占据图 + path)')

    pcd_save_arg = DeclareLaunchArgument(
        'pcd_save', default_value='',
        description='是否把建图点云落盘(先验地图用)。留空 = 用 point_lio 的 yaml '
                    '(现为 false);显式 true/false 才覆盖。注意:只在节点【正常退出】'
                    '(Ctrl+C)时写一次,写到 ./PCD/scans.pcd(相对运行本 launch 的目录)')

    use_octomap_arg = DeclareLaunchArgument(
        'use_octomap', default_value='true',
        description='是否启动 octomap_server(3D 占据栅格)。需要系统包 ros-jazzy-octomap-server;'
                    '没装时本 launch 会自动跳过并提示装法,不影响驱动/point_lio/后端')

    resolution_arg = DeclareLaunchArgument('resolution', default_value='')
    max_range_arg = DeclareLaunchArgument('max_range', default_value='')

    backend_arg = DeclareLaunchArgument(
        'backend', default_value='true',
        description='是否启动 point_lio_backend(回环检测 + 位姿图)。true 时 octomap 与 rviz '
                    '切到 map 系;false 时用 camera_init 系')

    relocalization_arg = DeclareLaunchArgument(
        'relocalization', default_value='true')

    backend_save_arg = DeclareLaunchArgument('backend_save', default_value='')

    backend_pcd_path_arg = DeclareLaunchArgument(
        'backend_pcd_path', default_value='',
        description='后端 PCD 路径，留空使用 YAML 中的 output.pcd_path')

    ground_segmentation_arg = DeclareLaunchArgument(
        'ground_segmentation', default_value='true')

    filter_arg = DeclareLaunchArgument(
        'filter', default_value='true',
        description='是否启动 filter(在线剔除行人点云)。开启时 ground_segmentation '
                    '与 octomap 改吃 /filter/cloud_static')

    filter_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('filter'),
            'launch', 'filter.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('filter')),
    )

    occupancy_map_2d_arg = DeclareLaunchArgument(
        'occupancy_map_2d', default_value='true')

    costmap_arg = DeclareLaunchArgument(
        'costmap', default_value='true',
        description='是否启动 costmap_2d(滚动窗口局部代价地图,0.05 m,Z-aware DDA)')

    esdf_arg = DeclareLaunchArgument(
        'esdf', default_value='true',
        description='是否启动 esdf(Felzenszwalb 距离场,供规划启发式与碰撞半径查询)')

    robot_model_arg = DeclareLaunchArgument(
        'robot_model', default_value='true',
        description='是否启动 robot_model(足迹多边形/内切外接半径/速度加速度限幅/robot_description)')

    planner_arg = DeclareLaunchArgument(
        'planner', default_value='true',
        description='是否启动 planner(Octile A* / Theta* + 足迹碰撞的全局规划)')
    local_planner_arg = DeclareLaunchArgument(
        'local_planner', default_value='true',
        description='是否启用局部 DWA 控制器')
    local_obstacle_mode_arg = DeclareLaunchArgument(
        'local_obstacle_mode', default_value='obstacle_grid',
        choices=['obstacle_grid', 'esdf_clearance'])
    local_planner_cmd_vel_arg = DeclareLaunchArgument(
        'local_planner_cmd_vel_topic', default_value='/cmd_vel_nav',
        description='nav2 局部规划 TwistStamped 输出话题(astrall 驱动链用 /cmd_vel_nav)')
    local_planner_publish_cmd_vel_arg = DeclareLaunchArgument(
        'local_planner_publish_cmd_vel', default_value=LaunchConfiguration('robot_control'),
        description='nav2 局部规划是否直接发布 TwistStamped;false 时只发 LocalTrajectory 给 robot_control')
    local_planner_odom_arg = DeclareLaunchArgument(
        'local_planner_odom_topic', default_value=IfElseSubstitution(
            LaunchConfiguration('sim'), if_value='/odom', else_value='/aft_mapped_to_init'),
        description='nav2 局部规划使用的里程计话题(真机 /aft_mapped_to_init)')
    robot_control_arg = DeclareLaunchArgument(
        'robot_control', default_value='true',
        description='是否启动 robot_control(通用底盘适配:纯跟踪跟轨迹,输出 /cmd_vel 或 /ackermann_cmd)')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false')

    use_driver_arg = DeclareLaunchArgument(
        'use_driver', default_value='true')

    sim_arg = DeclareLaunchArgument(
        'sim', default_value='false',
        description='是否用 Gazebo Harmonic 仿真替代真实驱动(sim:射线投射雷达 + IMU)')

    sim_headless_arg = DeclareLaunchArgument(
        'sim_headless', default_value='false',
        description='sim:=true 时是否关闭 Gazebo GUI')

    sim_world_arg = DeclareLaunchArgument(
        'sim_world', default_value='room',
        description='sim:=true 时使用的 Gazebo 场景')

    sim_world_file_arg = DeclareLaunchArgument(
        'sim_world_file', default_value='',
        description='自定义仿真 SDF 路径，覆盖 sim_world')

    mount_pitch_arg = DeclareLaunchArgument(
        'mount_pitch', default_value='0.0',
        description='雷达相对底盘的俯仰安装角(rad),0 = 与底盘平行,0.5236 = 前倾 30 度')

    mount_roll_arg = DeclareLaunchArgument(
        'mount_roll', default_value='0.0', description='雷达相对底盘的横滚安装角(rad)')

    mount_yaw_arg = DeclareLaunchArgument(
        'mount_yaw', default_value='0.0', description='雷达相对底盘的偏航安装角(rad)')

    mount_x_arg = DeclareLaunchArgument('mount_x', default_value='0.10')
    mount_y_arg = DeclareLaunchArgument('mount_y', default_value='0.0')
    mount_z_arg = DeclareLaunchArgument('mount_z', default_value='0.24')

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('mid360_driver'),
            'launch', 'mid360_driver.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_driver')),
    )

    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('sim'),
            'launch', 'sim.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'headless': LaunchConfiguration('sim_headless'),
            'world': LaunchConfiguration('sim_world'),
            'world_file': LaunchConfiguration('sim_world_file'),
            'mount_x': LaunchConfiguration('mount_x'),
            'mount_y': LaunchConfiguration('mount_y'),
            'mount_z': LaunchConfiguration('mount_z'),
            'mount_roll': LaunchConfiguration('mount_roll'),
            'mount_pitch': LaunchConfiguration('mount_pitch'),
            'mount_yaw': LaunchConfiguration('mount_yaw'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('sim')),
    )

    point_lio = GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('point_lio'),
            'launch', 'mapping_mid360.launch.py',
        ])),
        launch_arguments={
            'pcd_save': LaunchConfiguration('pcd_save'),
            'gravity_align': LaunchConfiguration('gravity_align'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )])

    def _relocalization_include(context):
        launch_args = {'use_sim_time': LaunchConfiguration('use_sim_time')}
        params_file = context.perform_substitution(
            LaunchConfiguration('relocalization_params_file')).strip()
        # IncludeLaunchDescription inherits parent launch configurations, so an omitted child
        # argument can still inherit this empty value and turn it into the current directory.
        if not params_file:
            params_file = PathJoinSubstitution([
                FindPackageShare('relocalization'), 'config', 'mid360.yaml',
            ]).perform(context)
        launch_args['relocalization_params_file'] = params_file
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('relocalization'),
                'launch', 'relocalization.launch.py',
            ])),
            launch_arguments=launch_args.items(),
        )]

    relocalization = OpaqueFunction(
        function=_relocalization_include,
        condition=IfCondition(LaunchConfiguration('relocalization')),
    )

    relocalization_params_file_arg = DeclareLaunchArgument(
        'relocalization_params_file', default_value='',
        description='重定位参数 yaml；留空 = 包装默认(先验图 PCD/backend_map.pcd)。'
                    '多 session 融合时指向改好 map.path 的副本')

    def _ground_segmentation(context):
        use_filter = context.perform_substitution(
            LaunchConfiguration('filter')).strip().lower() in ('1', 'true', 'yes', 'on')
        actions = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('ground_segmentation'),
                'launch', 'ground_segmentation.launch.py',
            ])),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'cloud_topic': '/filter/cloud_static' if use_filter else '',
                'node_name': 'ground_segmentation',
                'ground_topic': '/ground_segmentation/ground',
                'nonground_topic': '/ground_segmentation/nonground',
            }.items(),
            condition=IfCondition(LaunchConfiguration('ground_segmentation')),
        )]
        if use_filter:
            # The static global map consumes pedestrian-filtered scans. The rolling local costmap
            # consumes the self-only filtered scan so people and other dynamic obstacles remain visible.
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('ground_segmentation'),
                    'launch', 'ground_segmentation.launch.py',
                ])),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'cloud_topic': '/filter/cloud_self_filtered',
                    'node_name': 'ground_segmentation_local',
                    'ground_topic': '/ground_segmentation/local/ground',
                    'nonground_topic': '/ground_segmentation/local/nonground',
                }.items(),
                condition=IfCondition(LaunchConfiguration('ground_segmentation')),
            ))
        return actions

    occupancy_map_2d = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('occupancy_map_2d'),
            'launch', 'occupancy_map_2d.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('occupancy_map_2d')),
    )

    costmap_2d = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('costmap_2d'),
            'launch', 'costmap_2d.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'ground_radius': LaunchConfiguration('costmap_ground_radius'),
            'sim_ground': LaunchConfiguration('sim'),
            'ground_topic': IfElseSubstitution(
                LaunchConfiguration('filter'),
                if_value='/ground_segmentation/local/ground',
                else_value='/ground_segmentation/ground'),
            'nonground_topic': IfElseSubstitution(
                LaunchConfiguration('filter'),
                if_value='/ground_segmentation/local/nonground',
                else_value='/ground_segmentation/nonground'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('costmap')),
    )

    esdf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('esdf'),
            'launch', 'esdf.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'local_esdf': EqualsSubstitution(LaunchConfiguration('local_obstacle_mode'),
                                             'esdf_clearance'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('esdf')),
    )

    robot_model = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('robot_model'),
            'launch', 'robot_model.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'mount_x': LaunchConfiguration('mount_x'),
            'mount_y': LaunchConfiguration('mount_y'),
            'mount_z': LaunchConfiguration('mount_z'),
            'mount_roll': LaunchConfiguration('mount_roll'),
            'mount_pitch': LaunchConfiguration('mount_pitch'),
            'mount_yaw': LaunchConfiguration('mount_yaw'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('robot_model')),
    )

    planner_node = GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('planner'),
            'launch', 'planner.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'local_planner': LaunchConfiguration('local_planner'),
            'local_obstacle_mode': LaunchConfiguration('local_obstacle_mode'),
            'local_planner_cmd_vel_topic': LaunchConfiguration('local_planner_cmd_vel_topic'),
            'local_planner_publish_cmd_vel':
                LaunchConfiguration('local_planner_publish_cmd_vel'),
            'local_planner_odom_topic': LaunchConfiguration('local_planner_odom_topic'),
            'controller_profile': LaunchConfiguration('controller_profile'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('planner')),
    )])

    foxglove_arg = DeclareLaunchArgument(
        'foxglove', default_value='true',
        description='是否启动 foxglove_bridge(Web 上位机的 ws://:8765 二进制通道)')

    foxglove_port_arg = DeclareLaunchArgument(
        'foxglove_port', default_value='8765', description='foxglove_bridge 监听端口')

    rosbridge_arg = DeclareLaunchArgument(
        'rosbridge', default_value='false',
        description='是否启动 rosbridge_server(Web 上位机 JSON 通道 ws://:9090)')

    rosbridge_port_arg = DeclareLaunchArgument(
        'rosbridge_port', default_value='9090')

    def _rosbridge_include(context):
        raw = context.perform_substitution(LaunchConfiguration('rosbridge')).strip().lower()
        if raw in ('0', 'false', 'no', 'off', ''):
            return []
        try:
            get_package_prefix('rosbridge_server')
        except Exception:
            raise RuntimeError(
                'rosbridge:=true 需要 rosbridge_server。\n'
                '  安装:sudo apt install ros-jazzy-rosbridge-suite\n'
                '  或先关掉:加 rosbridge:=false')
        port = context.perform_substitution(LaunchConfiguration('rosbridge_port'))
        return [IncludeLaunchDescription(
            AnyLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('rosbridge_server'),
                'launch', 'rosbridge_websocket_launch.xml',
            ])),
            launch_arguments={'port': port}.items(),
        )]

    console_arg = DeclareLaunchArgument(
        'console', default_value='true',
        description='是否启动 nav_web 后端 API(内部监听 127.0.0.1:<console_port>,'
                    '由 18090 的 Nuxt/Nitro 代理访问)')

    console_port_arg = DeclareLaunchArgument(
        'console_port', default_value='18091',
        description='nav_web 后端 API 内部端口(Nitro 反向代理目标)')

    chassis_enabled_topic_arg = DeclareLaunchArgument(
        'chassis_enabled_topic', default_value='/astrall/enabled',
        description='底盘速度转发使能状态话题')
    chassis_enable_service_arg = DeclareLaunchArgument(
        'chassis_enable_service', default_value='/astrall/enable',
        description='底盘速度转发使能服务')

    def _console_include(context):
        raw = context.perform_substitution(LaunchConfiguration('console')).strip().lower()
        if raw in ('0', 'false', 'no', 'off', ''):
            return []
        try:
            get_package_prefix('nav_web')
        except Exception:
            raise RuntimeError(
                'console:=true 需要 nav_web 包。\n'
                '  构建:colcon build --packages-select nav_web\n'
                '  或先关掉:加 console:=false')
        port = context.perform_substitution(LaunchConfiguration('console_port'))
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('nav_web'),
                'launch', 'nav_web.launch.py',
            ])),
            launch_arguments={
                'port': port,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'map_topic': LaunchConfiguration('map_topic_name'),
                'chassis_enabled_topic': LaunchConfiguration('chassis_enabled_topic'),
                'chassis_enable_service': LaunchConfiguration('chassis_enable_service'),
            }.items(),
        )]

    map_topic_name_arg = DeclareLaunchArgument(
        'map_topic_name', default_value='/occupancy_map_2d/map')

    def _foxglove_include(context):
        raw = context.perform_substitution(LaunchConfiguration('foxglove')).strip().lower()
        if raw in ('0', 'false', 'no', 'off', ''):
            return []
        try:
            get_package_prefix('foxglove_bridge')
        except Exception:
            raise RuntimeError(
                'foxglove:=true 需要 foxglove_bridge,但当前环境里找不到它。\n'
                '  安装:sudo apt install ros-jazzy-foxglove-bridge\n'
                '  或先关掉:加 foxglove:=false')
        port = context.perform_substitution(LaunchConfiguration('foxglove_port'))
        return [Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            # 每个 topic 一条 "Advertising new channel ..."（60+ 行）纯属噪音，压到 WARN。
            ros_arguments=['--log-level', 'foxglove_bridge:=warn'],
            parameters=[{
                'port': int(port),
                'address': '0.0.0.0',
                # Lichtblick 只用于观测；写入能力由 ORION 导航控制页提供。
                'capabilities': ['connectionGraph', 'assets'],
                'topic_whitelist': [
                    r'^/(tf|tf_static|clock|joint_states|robot_description)$',
                    r'^/backend/(map_points|path|loop_markers)$',
                    r'^/(occupancy_map_2d/map|costmap_2d/grid)$',
                    r'^/octomap_point_cloud_centers$',
                    r'^/esdf/(local|global)/points$',
                    r'^/planner/(path|path_raw|local_markers)$',
                    r'^/robot_footprint$',
                    r'^/(cloud_registered|ground_segmentation/(ground|nonground))$',
                ],
                # ROS parameters cannot represent empty arrays (launch serializes them as `()`),
                # so use a regex that cannot match a valid ROS name to keep these disabled.
                'service_whitelist': ['^$'],
                'param_whitelist': ['^$'],
                'client_topic_whitelist': ['^$'],
                'sysinfo': False,
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        )]

    robot_control_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('robot_control'),
            'launch', 'robot_control.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'control_source': IfElseSubstitution(
                LaunchConfiguration('local_planner_publish_cmd_vel'),
                if_value='velocity', else_value='trajectory'),
            'nav_cmd_vel_topic': LaunchConfiguration('local_planner_cmd_vel_topic'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('robot_control')),
    )

    def _backend_include(context):
        raw = context.perform_substitution(LaunchConfiguration('backend')).strip().lower()
        if raw in ('0', 'false', 'no', 'off', ''):
            return []
        try:
            get_package_prefix('point_lio_backend')
        except PackageNotFoundError as exc:
            raise RuntimeError(
                '找不到 point_lio_backend。请先在工作区执行 '
                'colcon build --packages-up-to point_lio_backend，'
                '再执行 source install/setup.bash。') from exc
        backend_save = context.perform_substitution(
            LaunchConfiguration('backend_save')).strip()
        use_relocalization = context.perform_substitution(
            LaunchConfiguration('relocalization')).strip().lower() in ('1', 'true', 'yes', 'on')
        wall_align = context.perform_substitution(LaunchConfiguration('wall_align')).strip().lower()
        if use_relocalization:
            if wall_align in ('1', 'true', 'yes', 'on'):
                print('[slam] 沿用先验地图坐标，已忽略 wall_align。', flush=True)
            wall_align = 'false'
        if not backend_save and use_relocalization:
            backend_save = 'false'
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('point_lio_backend'),
                'launch', 'backend_mid360.launch.py',
            ])),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'save_pcd': backend_save,
                'gravity_align': LaunchConfiguration('gravity_align'),
                'wall_align': wall_align,
                'require_relocalization': LaunchConfiguration('require_relocalization'),
                'wall_align_wait_sec': LaunchConfiguration('wall_align_wait_sec'),
                'floor_filter': LaunchConfiguration('floor_filter'),
                'floor_filter_mode': LaunchConfiguration('floor_filter_mode'),
                'pcd_path': LaunchConfiguration('backend_pcd_path'),
            }.items(),
        )]

    def _octomap_and_rviz(context):
        """按 backend / octomap 可用性组装 octomap + rviz。

        backend=true 时 octomap 用 map 系(后端发布 map->camera_init),false 时退回
        camera_init 系。octomap 系统包没装时只跳过对应功能并提示,不拖垮核心链路。
        """
        def _is_on(name):
            return context.perform_substitution(
                LaunchConfiguration(name)).strip().lower() in ('1', 'true', 'yes', 'on')

        use_backend = _is_on('backend')
        has_rviz = _has_package('rviz2')
        want_rviz = _is_on('rviz') and has_rviz
        if _is_on('rviz') and not has_rviz:
            print('[bringup] 本机没有 rviz2,已跳过可视化(其余链路照常)', flush=True)
        want_octomap = _is_on('use_octomap')
        has_octomap_server = _has_package('octomap_server')
        has_octomap_rviz = _has_package('octomap_rviz_plugins')

        actions = []
        if want_octomap and has_octomap_server:
            params = [PathJoinSubstitution([
                FindPackageShare('bringup'), 'config', 'octomap.yaml',
            ]).perform(context)]
            override = {'use_sim_time': _is_on('use_sim_time')}
            if use_backend:
                override['frame_id'] = 'map'
            for arg_name, (param_name, cast) in OCTOMAP_OVERRIDABLE.items():
                raw = context.perform_substitution(LaunchConfiguration(arg_name)).strip()
                if not raw:
                    continue
                value = cast(raw)
                top, _, leaf = param_name.partition('.')
                if leaf:
                    override.setdefault(top, {})[leaf] = value
                else:
                    override[top] = value
            params.append(override)
            actions.append(Node(
                package='octomap_server',
                executable='octomap_server_node',
                name='octomap_server',
                output='screen',
                parameters=params,
                remappings=[('cloud_in', '/filter/cloud_static' if _is_on(
                    'filter') else '/cloud_registered_body')],
            ))
        elif want_octomap:
            print('[mid360] ⚠ 本机没有 octomap_server,已跳过 3D 占据栅格(其余链路照常)。'
                  '\n[mid360]   需要的话: sudo apt install ros-jazzy-octomap-server '
                  'ros-jazzy-octomap-rviz-plugins', flush=True)
        # 2D 落盘不依赖 octomap:之前挂在 octomap 分支里,一关 use_octomap 就
        # 静默不存 2D 图(PCD/ 不存在时还会白跑一趟)。
        if _is_on('occupancy_map_2d') and _is_on('save_occupancy_map'):
            actions.append(Node(
                package='bringup',
                executable='map_watchdog',
                name='map_watchdog',
                output='screen',
                parameters=[{
                    'out_dir': 'PCD',
                    'map2d_topic': '/occupancy_map_2d/map',
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool),
                }],
            ))
        if not has_octomap_rviz and want_rviz:
            print('[mid360] 提示: 没装 octomap_rviz_plugins,rviz 会用去掉 octomap 显示的配置',
                  flush=True)

        if want_rviz:
            from launch_ros.substitutions import FindPackageShare as _FPS
            template = PathJoinSubstitution([
                _FPS('bringup'), 'rviz', 'slam.rviz',
            ]).perform(context)
            rviz_cfg = _prepare_rviz_config(
                template,
                fixed_frame='map' if use_backend else 'camera_init',
                drop_octomap_plugin=not has_octomap_rviz,
                use_nav2_costmap=_is_on('planner') and _is_on('local_planner'))
            # octomap_rviz_plugins 2.1.0 的 .so 缺 liboctomap 的 DT_NEEDED,
            # 不预加载会 dlopen 失败(undefined symbol OcTreeStamped)。
            # 必须用 additional_env:env= 会替换整个环境,冲掉 LD_LIBRARY_PATH。
            preload = _octomap_preload()
            if not preload:
                print('[mid360] 提示: 没找到 liboctomap.so,rviz 的 octomap 插件可能加载失败',
                      flush=True)
            rviz_env = {'LD_PRELOAD': preload} if preload else {}
            actions.append(TimerAction(period=3.0, actions=[Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', rviz_cfg],
                # "Stereo is NOT SUPPORTED"/"Trying to create a map ..." 这类 INFO 只是噪音。
                ros_arguments=['--log-level', 'rviz2:=warn'],
                parameters=[{'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool)}],
                additional_env=rviz_env,
            )]))
        return actions

    return LaunchDescription([
        sim_arg,
        robot_control_arg,
        DeclareLaunchArgument('gravity_align', default_value='true'),
        DeclareLaunchArgument('wall_align', default_value='',
                              description='新建地图时按启动位置的正交墙面自动对齐航向'),
        DeclareLaunchArgument('wall_align_wait_sec', default_value='',
                              description='等待墙面对齐的最大雷达时长，留空使用 MID-360 YAML 默认值'),
        DeclareLaunchArgument('floor_filter', default_value='',
                              description='过滤地板下方的虚点，留空使用 MID-360 YAML 默认值'),
        DeclareLaunchArgument('floor_filter_mode', default_value='',
                              description='multiview 或 local，留空使用 MID-360 YAML 默认值'),
        DeclareLaunchArgument('costmap_ground_radius', default_value='',
                              description='覆盖局部代价地图的地面拟合半径'),
        DeclareLaunchArgument('save_occupancy_map', default_value='true'),
        DeclareLaunchArgument('require_relocalization', default_value='false'),
        DeclareLaunchArgument('controller_profile', default_value='default',
                              choices=['default', 'astrall', 'm20', 'm20_sdk']),
        rviz_arg,
        pcd_save_arg,
        backend_arg,
        use_octomap_arg,
        resolution_arg,
        max_range_arg,
        relocalization_arg,
        relocalization_params_file_arg,
        backend_save_arg,
        backend_pcd_path_arg,
        ground_segmentation_arg,
        occupancy_map_2d_arg,
        costmap_arg,
        esdf_arg,
        robot_model_arg,
        planner_arg,
        local_planner_arg,
        local_obstacle_mode_arg,
        local_planner_cmd_vel_arg,
        local_planner_publish_cmd_vel_arg,
        local_planner_odom_arg,
        use_sim_time_arg,
        use_driver_arg,
        sim_headless_arg,
        sim_world_arg,
        sim_world_file_arg,
        mount_pitch_arg,
        mount_roll_arg,
        mount_yaw_arg,
        mount_x_arg,
        mount_y_arg,
        mount_z_arg,
        driver,
        simulator,
        point_lio,
        relocalization,
        filter_arg,
        filter_node,
        OpaqueFunction(function=_ground_segmentation),
        occupancy_map_2d,
        costmap_2d,
        esdf,
        robot_model,
        planner_node,
        robot_control_node,
        foxglove_arg,
        foxglove_port_arg,
        map_topic_name_arg,
        rosbridge_arg,
        rosbridge_port_arg,
        OpaqueFunction(function=_rosbridge_include),
        console_arg,
        console_port_arg,
        chassis_enabled_topic_arg,
        chassis_enable_service_arg,
        OpaqueFunction(function=_console_include),
        OpaqueFunction(function=_foxglove_include),
        OpaqueFunction(function=_backend_include),
        OpaqueFunction(function=_octomap_and_rviz),
    ])
