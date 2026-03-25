#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import cv2
import numpy as np
import math

class RoiFingerControlNode(Node):
    def __init__(self):
        super().__init__('roi_finger_control_node')
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cap = cv2.VideoCapture(0)
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        # --- 优化1：使用 YCrCb 颜色空间 (比HSV抗光照干扰强) ---
        # Y: 亮度, Cr: 红色分量, Cb: 蓝色分量
        # 这是一个比较通用的亚洲人肤色范围
        self.lower_skin = np.array([0, 133, 77], dtype=np.uint8)
        self.upper_skin = np.array([255, 173, 127], dtype=np.uint8)

        self.get_logger().info("【抗干扰版】已启动")
        self.get_logger().info("请务必将手放入【绿色方框】内进行控制！")

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            return

        frame = cv2.flip(frame, 1)
        h, w, _ = frame.shape
        
        # --- 优化2：定义 ROI (感兴趣区域) ---
        # 我们只处理屏幕右侧 300x300 的区域，忽略其他背景
        # 坐标格式: [y1:y2, x1:x2]
        roi_top = 50
        roi_bottom = 350
        roi_left = w - 350
        roi_right = w - 50
        
        # 抠出这块图像
        roi = frame[roi_top:roi_bottom, roi_left:roi_right]
        
        # 1. 在 ROI 区域内进行处理
        # 转换到 YCrCb
        ycrcb = cv2.cvtColor(roi, cv2.COLOR_BGR2YCrCb)
        
        # 2. 生成掩膜
        mask = cv2.inRange(ycrcb, self.lower_skin, self.upper_skin)
        
        # 3. 形态学处理 (去除噪点)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.erode(mask, kernel, iterations=1)  # 腐蚀：去掉背景里的细小噪点
        mask = cv2.dilate(mask, kernel, iterations=2) # 膨胀：让手变实心
        
        # 稍微模糊一下边缘
        mask = cv2.GaussianBlur(mask, (5, 5), 0)
        
        # 4. 寻找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        
        twist = Twist()
        finger_count = 0
        
        # 在主画面上画出绿色的框，提示用户
        cv2.rectangle(frame, (roi_left, roi_top), (roi_right, roi_bottom), (0, 255, 0), 2)
        cv2.putText(frame, "Put Hand Here", (roi_left, roi_top - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        if len(contours) > 0:
            # 找最大轮廓
            contour = max(contours, key=lambda x: cv2.contourArea(x))
            
            # 只有面积足够大才算手 (防止框里进来一点点背景杂色)
            if cv2.contourArea(contour) > 2000:
                
                # 计算凸包
                hull = cv2.convexHull(contour, returnPoints=False)
                
                if len(hull) > 3:
                    defects = cv2.convexityDefects(contour, hull)
                    if defects is not None:
                        count = 0
                        for i in range(defects.shape[0]):
                            s, e, f, d = defects[i, 0]
                            # 注意：这里的坐标是相对于 ROI 的，不是全图
                            start = tuple(contour[s][0])
                            end = tuple(contour[e][0])
                            far = tuple(contour[f][0])
                            
                            a = math.sqrt((end[0] - start[0])**2 + (end[1] - start[1])**2)
                            b = math.sqrt((far[0] - start[0])**2 + (far[1] - start[1])**2)
                            c = math.sqrt((end[0] - far[0])**2 + (end[1] - far[1])**2)
                            
                            angle = math.acos((b**2 + c**2 - a**2) / (2*b*c)) * 57
                            
                            # 判定逻辑
                            if angle <= 90 and d > 8000:
                                count += 1
                                # 在 ROI 视图上画红点
                                cv2.circle(roi, far, 5, [0, 0, 255], -1)

                        finger_count = count + 1
                
                # 在 ROI 上画轮廓
                cv2.drawContours(roi, [contour], -1, (0, 255, 0), 2)

        # --- 控制逻辑 ---
        cmd_text = "STOP"
        if finger_count == 1:
            twist.linear.x = 0.5
            cmd_text = "FORWARD (1)"
        elif finger_count == 2:
            twist.linear.x = -0.5
            cmd_text = "BACKWARD (2)"
        elif finger_count == 3:
            twist.angular.z = 1.0
            cmd_text = "LEFT (3)"
        elif finger_count == 4:
            twist.angular.z = -1.0
            cmd_text = "RIGHT (4)"
        elif finger_count >= 5:
             # 张开手掌停止
            cmd_text = "STOP (5)"
        
        self.publisher_.publish(twist)

        # 显示文本 (在主图上)
        cv2.putText(frame, cmd_text, (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3)
        
        # 显示 ROI 处理后的黑白图 (方便调试干扰)
        cv2.imshow("Binary Mask (ROI)", mask)
        # 显示主图
        cv2.imshow("ROI Finger Control", frame)
        cv2.waitKey(1)

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = RoiFingerControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import cv2
import numpy as np
import math

class RoiFingerControlNode(Node):
    def __init__(self):
        super().__init__('roi_finger_control_node')
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cap = cv2.VideoCapture(0)
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        # --- 优化1：使用 YCrCb 颜色空间 (比HSV抗光照干扰强) ---
        # Y: 亮度, Cr: 红色分量, Cb: 蓝色分量
        # 这是一个比较通用的亚洲人肤色范围
        self.lower_skin = np.array([0, 133, 77], dtype=np.uint8)
        self.upper_skin = np.array([255, 173, 127], dtype=np.uint8)

        self.get_logger().info("【抗干扰版】已启动")
        self.get_logger().info("请务必将手放入【绿色方框】内进行控制！")

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            return

        frame = cv2.flip(frame, 1)
        h, w, _ = frame.shape
        
        # --- 优化2：定义 ROI (感兴趣区域) ---
        # 我们只处理屏幕右侧 300x300 的区域，忽略其他背景
        # 坐标格式: [y1:y2, x1:x2]
        roi_top = 50
        roi_bottom = 350
        roi_left = w - 350
        roi_right = w - 50
        
        # 抠出这块图像
        roi = frame[roi_top:roi_bottom, roi_left:roi_right]
        
        # 1. 在 ROI 区域内进行处理
        # 转换到 YCrCb
        ycrcb = cv2.cvtColor(roi, cv2.COLOR_BGR2YCrCb)
        
        # 2. 生成掩膜
        mask = cv2.inRange(ycrcb, self.lower_skin, self.upper_skin)
        
        # 3. 形态学处理 (去除噪点)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.erode(mask, kernel, iterations=1)  # 腐蚀：去掉背景里的细小噪点
        mask = cv2.dilate(mask, kernel, iterations=2) # 膨胀：让手变实心
        
        # 稍微模糊一下边缘
        mask = cv2.GaussianBlur(mask, (5, 5), 0)
        
        # 4. 寻找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        
        twist = Twist()
        finger_count = 0
        
        # 在主画面上画出绿色的框，提示用户
        cv2.rectangle(frame, (roi_left, roi_top), (roi_right, roi_bottom), (0, 255, 0), 2)
        cv2.putText(frame, "Put Hand Here", (roi_left, roi_top - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        if len(contours) > 0:
            # 找最大轮廓
            contour = max(contours, key=lambda x: cv2.contourArea(x))
            
            # 只有面积足够大才算手 (防止框里进来一点点背景杂色)
            if cv2.contourArea(contour) > 2000:
                
                # 计算凸包
                hull = cv2.convexHull(contour, returnPoints=False)
                
                if len(hull) > 3:
                    defects = cv2.convexityDefects(contour, hull)
                    if defects is not None:
                        count = 0
                        for i in range(defects.shape[0]):
                            s, e, f, d = defects[i, 0]
                            # 注意：这里的坐标是相对于 ROI 的，不是全图
                            start = tuple(contour[s][0])
                            end = tuple(contour[e][0])
                            far = tuple(contour[f][0])
                            
                            a = math.sqrt((end[0] - start[0])**2 + (end[1] - start[1])**2)
                            b = math.sqrt((far[0] - start[0])**2 + (far[1] - start[1])**2)
                            c = math.sqrt((end[0] - far[0])**2 + (end[1] - far[1])**2)
                            
                            angle = math.acos((b**2 + c**2 - a**2) / (2*b*c)) * 57
                            
                            # 判定逻辑
                            if angle <= 90 and d > 8000:
                                count += 1
                                # 在 ROI 视图上画红点
                                cv2.circle(roi, far, 5, [0, 0, 255], -1)

                        finger_count = count + 1
                
                # 在 ROI 上画轮廓
                cv2.drawContours(roi, [contour], -1, (0, 255, 0), 2)

        # --- 控制逻辑 ---
        cmd_text = "STOP"
        if finger_count == 1:
            twist.linear.x = 0.5
            cmd_text = "FORWARD (1)"
        elif finger_count == 2:
            twist.linear.x = -0.5
            cmd_text = "BACKWARD (2)"
        elif finger_count == 3:
            twist.angular.z = 1.0
            cmd_text = "LEFT (3)"
        elif finger_count == 4:
            twist.angular.z = -1.0
            cmd_text = "RIGHT (4)"
        elif finger_count >= 5:
             # 张开手掌停止
            cmd_text = "STOP (5)"
        
        self.publisher_.publish(twist)

        # 显示文本 (在主图上)
        cv2.putText(frame, cmd_text, (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3)
        
        # 显示 ROI 处理后的黑白图 (方便调试干扰)
        cv2.imshow("Binary Mask (ROI)", mask)
        # 显示主图
        cv2.imshow("ROI Finger Control", frame)
        cv2.waitKey(1)

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = RoiFingerControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import cv2
import numpy as np
import math

class RoiFingerControlNode(Node):
    def __init__(self):
        super().__init__('roi_finger_control_node')
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cap = cv2.VideoCapture(0)
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        # --- 优化1：使用 YCrCb 颜色空间 (比HSV抗光照干扰强) ---
        # Y: 亮度, Cr: 红色分量, Cb: 蓝色分量
        # 这是一个比较通用的亚洲人肤色范围
        self.lower_skin = np.array([0, 133, 77], dtype=np.uint8)
        self.upper_skin = np.array([255, 173, 127], dtype=np.uint8)

        self.get_logger().info("【抗干扰版】已启动")
        self.get_logger().info("请务必将手放入【绿色方框】内进行控制！")

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            return

        frame = cv2.flip(frame, 1)
        h, w, _ = frame.shape
        
        # --- 优化2：定义 ROI (感兴趣区域) ---
        # 我们只处理屏幕右侧 300x300 的区域，忽略其他背景
        # 坐标格式: [y1:y2, x1:x2]
        roi_top = 50
        roi_bottom = 350
        roi_left = w - 350
        roi_right = w - 50
        
        # 抠出这块图像
        roi = frame[roi_top:roi_bottom, roi_left:roi_right]
        
        # 1. 在 ROI 区域内进行处理
        # 转换到 YCrCb
        ycrcb = cv2.cvtColor(roi, cv2.COLOR_BGR2YCrCb)
        
        # 2. 生成掩膜
        mask = cv2.inRange(ycrcb, self.lower_skin, self.upper_skin)
        
        # 3. 形态学处理 (去除噪点)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.erode(mask, kernel, iterations=1)  # 腐蚀：去掉背景里的细小噪点
        mask = cv2.dilate(mask, kernel, iterations=2) # 膨胀：让手变实心
        
        # 稍微模糊一下边缘
        mask = cv2.GaussianBlur(mask, (5, 5), 0)
        
        # 4. 寻找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        
        twist = Twist()
        finger_count = 0
        
        # 在主画面上画出绿色的框，提示用户
        cv2.rectangle(frame, (roi_left, roi_top), (roi_right, roi_bottom), (0, 255, 0), 2)
        cv2.putText(frame, "Put Hand Here", (roi_left, roi_top - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        if len(contours) > 0:
            # 找最大轮廓
            contour = max(contours, key=lambda x: cv2.contourArea(x))
            
            # 只有面积足够大才算手 (防止框里进来一点点背景杂色)
            if cv2.contourArea(contour) > 2000:
                
                # 计算凸包
                hull = cv2.convexHull(contour, returnPoints=False)
                
                if len(hull) > 3:
                    defects = cv2.convexityDefects(contour, hull)
                    if defects is not None:
                        count = 0
                        for i in range(defects.shape[0]):
                            s, e, f, d = defects[i, 0]
                            # 注意：这里的坐标是相对于 ROI 的，不是全图
                            start = tuple(contour[s][0])
                            end = tuple(contour[e][0])
                            far = tuple(contour[f][0])
                            
                            a = math.sqrt((end[0] - start[0])**2 + (end[1] - start[1])**2)
                            b = math.sqrt((far[0] - start[0])**2 + (far[1] - start[1])**2)
                            c = math.sqrt((end[0] - far[0])**2 + (end[1] - far[1])**2)
                            
                            angle = math.acos((b**2 + c**2 - a**2) / (2*b*c)) * 57
                            
                            # 判定逻辑
                            if angle <= 90 and d > 8000:
                                count += 1
                                # 在 ROI 视图上画红点
                                cv2.circle(roi, far, 5, [0, 0, 255], -1)

                        finger_count = count + 1
                
                # 在 ROI 上画轮廓
                cv2.drawContours(roi, [contour], -1, (0, 255, 0), 2)

        # --- 控制逻辑 ---
        cmd_text = "STOP"
        if finger_count == 1:
            twist.linear.x = 0.5
            cmd_text = "FORWARD (1)"
        elif finger_count == 2:
            twist.linear.x = -0.5
            cmd_text = "BACKWARD (2)"
        elif finger_count == 3:
            twist.angular.z = 1.0
            cmd_text = "LEFT (3)"
        elif finger_count == 4:
            twist.angular.z = -1.0
            cmd_text = "RIGHT (4)"
        elif finger_count >= 5:
             # 张开手掌停止
            cmd_text = "STOP (5)"
        
        self.publisher_.publish(twist)

        # 显示文本 (在主图上)
        cv2.putText(frame, cmd_text, (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3)
        
        # 显示 ROI 处理后的黑白图 (方便调试干扰)
        cv2.imshow("Binary Mask (ROI)", mask)
        # 显示主图
        cv2.imshow("ROI Finger Control", frame)
        cv2.waitKey(1)

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = RoiFingerControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
