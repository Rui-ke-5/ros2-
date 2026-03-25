import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('robot_car_2') #获取包的路径
    urdf_path = os.path.join(pkg_share, 'urdf', 'robot_car_2.urdf.xacro') 
    #定义urdf文件路径 包路径/urdf/armrobot.urdf
    with open(urdf_path, 'r') as f:
        robot_description = f.read()
    
    return LaunchDescription([
    	#启动节点: 关节状态发布器-gui版本
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui'
        ),
        #启动节点: 机器人状态发布器
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description
            }]
        ),
        #启动节点: rviz2
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2'
        )
    ])

