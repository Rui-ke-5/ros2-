#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import cv2
import mediapipe as mp
import math

class GestureControlNode(Node):
    def __init__(self):
        super().__init__('gesture_control_node')
        
        # 1. 创建发布者，发布到 /cmd_vel (根据你的机器人话题修改，可能是 /model/vehicle_name/cmd_vel)
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # 2. 初始化 MediaPipe 手部识别
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.5)
        self.mp_drawing = mp.solutions.drawing_utils
        
        # 3. 打开摄像头
        self.cap = cv2.VideoCapture(0)
        
        # 定时器，处理图像并发布指令
        self.timer = self.create_timer(0.05, self.timer_callback) # 20Hz
        
        self.get_logger().info("手势控制节点已启动！请将手掌面向摄像头...")
        self.get_logger().info("操作说明: 手在画面中心=停止，上=前，下=后，左=左转，右=右转")

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            return

        # 镜像翻转，使得左右操作符合直觉
        frame = cv2.flip(frame, 1)
        h, w, _ = frame.shape
        
        # 转换颜色空间 RGB
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = self.hands.process(rgb_frame)
        
        twist = Twist()
        
        # 画面中心点
        center_x, center_y = w // 2, h // 2
        # 死区范围 (在这个框内认为是停止)
        dead_zone = 50 

        # 在画面上画出中心区
        cv2.rectangle(frame, (center_x - dead_zone, center_y - dead_zone), 
                      (center_x + dead_zone, center_y + dead_zone), (0, 255, 0), 2)

        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                # 获取手掌中心大概位置 (使用中指根部节点 9)
                lm = hand_landmarks.landmark[9] 
                cx, cy = int(lm.x * w), int(lm.y * h)
                
                # 画出手的位置
                cv2.circle(frame, (cx, cy), 10, (0, 0, 255), -1)
                self.mp_drawing.draw_landmarks(frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)

                # --- 核心控制逻辑 (虚拟摇杆) ---
                
                # 计算偏差
                diff_x = cx - center_x
                diff_y = center_y - cy # Y轴在图像中向下是正，所以反过来减
                
                # 线性速度 (前进/后退) - 映射 Y 轴偏差
                if abs(diff_y) > dead_zone:
                    # 简单的比例控制，除以系数来调整灵敏度
                    twist.linear.x = diff_y / 300.0 
                    # 限制最大速度
                    twist.linear.x = max(min(twist.linear.x, 1.0), -1.0)
                else:
                    twist.linear.x = 0.0

                # 角速度 (左右转向) - 映射 X 轴偏差
                if abs(diff_x) > dead_zone:
                    # 转向通常需要反向逻辑或更灵敏的系数
                    twist.angular.z = -diff_x / 200.0
                    twist.angular.z = max(min(twist.angular.z, 2.0), -2.0)
                else:
                    twist.angular.z = 0.0
                    
        else:
            # 如果没有检测到手，安全停车
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        # 发布指令
        self.publisher_.publish(twist)
        
        # 显示调试画面
        cv2.imshow('Gesture Control View', frame)
        cv2.waitKey(1)

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = GestureControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
