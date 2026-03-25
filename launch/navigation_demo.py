#!/usr/bin/env python3
import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped
from tf_transformations import quaternion_from_euler # 需要安装 sudo apt install ros-<distro>-tf-transformations

def create_pose(navigator, x, y, yaw):
    """辅助函数：创建一个PoseStamped消息"""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = 0.0 # 简化处理，实际需要四元数转换
    pose.pose.orientation.w = 1.0 # 简化处理
    
    # 如果你想精确控制朝向，可以使用 quaternion_from_euler (需要导入)
    # q = quaternion_from_euler(0, 0, yaw)
    # pose.pose.orientation.x = q[0]
    # pose.pose.orientation.y = q[1]
    # pose.pose.orientation.z = q[2]
    # pose.pose.orientation.w = q[3]
    return pose

def main():
    rclpy.init()
    
    # 1. 实例化导航器
    navigator = BasicNavigator()

    # 2. 设置初始位置 (这一步模拟了在 Rviz 中点击 "2D Pose Estimate")
    # 假设小车出生在原点 (0,0)，朝向为 0
    initial_pose = create_pose(navigator, 0.0, 0.0, 0.0)
    navigator.setInitialPose(initial_pose)

    # 等待 Nav2 启动完成
    navigator.waitUntilNav2Active()

    # --- 任务：去第一个点 ---
    print("正在前往目标点 A...")
    goal_pose_a = create_pose(navigator, 2.0, 1.0, 1.57) # x=2.0, y=1.0
    navigator.goToPose(goal_pose_a)

    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        # 这里可以打印剩余距离等信息
        # print(f'Distance remaining: {feedback.distance_remaining}')

    # 检查结果
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print('到达目标点 A!')
    else:
        print('目标 A 失败，原因:', result)
        return # 失败则退出

    # --- 任务：去第二个点 ---
    print("正在前往目标点 B...")
    goal_pose_b = create_pose(navigator, 0.5, -1.0, 0.0) # x=0.5, y=-1.0
    navigator.goToPose(goal_pose_b)

    while not navigator.isTaskComplete():
        pass # 等待完成

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print('到达目标点 B! 导航结束。')
    else:
        print('目标 B 失败。')

    rclpy.shutdown()

if __name__ == '__main__':
    main()
