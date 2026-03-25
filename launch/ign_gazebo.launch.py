import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    
    package_name = 'robot_car_2'
    pkg_share = get_package_share_directory(package_name)
    
    # 环境变量设置
    install_dir = os.path.dirname(pkg_share)
    resource_env = SetEnvironmentVariable(
      name='IGN_GAZEBO_RESOURCE_PATH', 
      value=install_dir
    )
    
    # --- 1. 定义文件路径 ---
    world_file = os.path.join(pkg_share, 'world', 'me332_final_project_6_0_ign.sdf')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot_car_2.urdf.xacro')
    ekf_config_path = os.path.join(pkg_share, 'config', 'ekf.yaml')
    
    # 配置文件路径
    nav2_params_path = os.path.join(pkg_share, 'config', 'my_nav2_params.yaml')
    slam_params_path = os.path.join(pkg_share, 'config', 'my_slam_params.yaml') 
    
    # 地图和 RViz
    default_map_path = os.path.join(pkg_share, 'map', 'final_map.yaml')
    default_rviz_config_path = os.path.join(pkg_share, 'rviz', 'rviz.rviz')

    # --- 2. 声明启动参数 ---
    # 控制是否开启 SLAM 建图 (True: 建图, False: 导航)
    slam_arg = DeclareLaunchArgument(
        name='slam',
        default_value='False',
        description='Whether to run SLAM'
    )

    rviz_arg = DeclareLaunchArgument(
        name='rvizconfig',
        default_value=default_rviz_config_path,
        description='Absolute path to rviz config file'
    )
    
    map_arg = DeclareLaunchArgument(
        name='map',
        default_value=default_map_path,
        description='Full path to map yaml file to load'
    )
    
    # 解析 URDF
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toxml()

    # --- 3. 节点定义 ---

    # A. 启动 Ignition Gazebo
    ign_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ros_ign_gazebo'), 'launch', 'ign_gazebo.launch.py')
        ]),
        launch_arguments={
            'ign_args': f'-r {world_file}'
        }.items()
    )
    
    # B. 机器人状态发布器
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True 
        }]
    )
    
    # C. 生成实体
    spawn_entity = Node(
        package='ros_ign_gazebo',
        executable='create',
        arguments=[
            '-name', 'robot_car_2',
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '0.0', '-z', '0.3'
        ],
        output='screen'
    )
    
    # D. 桥接器
    bridge = Node(
        package='ros_ign_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/camera/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model' 
        ],
        output='screen',
        parameters=[{'use_sim_time': True}],
        remappings=[
            ('/camera/image', '/camera/image_raw'),
            ('/camera/depth_image', '/camera/depth/image_raw'),
        ]
    )

    # E. EKF 节点 (提供 odom -> base_link)
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_config_path, 
            {'use_sim_time': True}
        ]
    )
    
    # F. Nav2 导航栈
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')
        ]),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'true',
            'params_file': nav2_params_path,
            'autostart': 'true',
            'slam': LaunchConfiguration('slam'),             
            'slam_params_file': slam_params_path,
            # 【关键修改】禁用 nav2 自带的 RViz，防止出现两个 RViz 窗口
            'use_rviz': 'False' 
        }.items()
    )

    # G. 你的自定义 RViz2 节点
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
        parameters=[{'use_sim_time': True}]
    )
        # 1. 修改后的广播器节点
    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
        parameters=[{'use_sim_time': True}] # ✅ 必须添加这一行
    )
    load_total_arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["total_arm_controller"],
        output="screen",
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        resource_env,
        slam_arg, 
        rviz_arg,
        map_arg,
        ign_gazebo,
        robot_state_publisher,
        spawn_entity,
        bridge,
        ekf_node,
        nav2_launch, 
        rviz_node,
        load_joint_state_broadcaster,
        load_total_arm_controller
    ])
