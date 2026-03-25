import os
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    ld = LaunchDescription()
    package_name = 'nav_slam'
    config_dir = get_package_share_directory(package_name)

    
    astar = Node( # 基于2d图规划路径
        package='nav_slam',
        executable='astar',
        name='astar',
        output='screen',
    )
    map_pub = Node( # 基于优化后的点构建2d地图/lio_sam/mapping/cloud_registered
        package='nav_slam',
        executable='map_pub',
        name='map_pub',
        output='screen',
    )
    odom_map_tf = Node(# 发布odom到map的坐标转换
        package='nav_slam',
        executable='odom_map_tf',
        name='odom_map_tf',
        output='screen',
    )
    points_pub_map = Node( # 发布优化后的点云
        package='nav_slam',
        executable='points_pub_map',
        name='points_pub_map',
        output='screen',
    )
    start_nav = Node(
        package='nav_slam',
        executable='start_nav',
        name='start_nav',
        output='screen',
    )
  
   
    ld.add_action(astar)
    ld.add_action(map_pub)
    ld.add_action(odom_map_tf)
    ld.add_action(points_pub_map)
    ld.add_action(start_nav)
 

    return ld
