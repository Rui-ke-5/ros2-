#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import sys
import json
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from vosk import Model, KaldiRecognizer
import pyaudio

class VoiceControlNode(Node):
    def __init__(self):
        super().__init__('voice_control_node')
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # ==========================================
        # 【重要】请修改为你的模型实际绝对路径
        # ==========================================
        model_path = "/home/liu/catkin_ws/src/robot_car_2/model/vosk_model"
        
        if not os.path.exists(model_path):
            self.get_logger().error(f"找不到模型路径: {model_path}")
            self.get_logger().error("请从 https://alphacephei.com/vosk/models 下载 vosk-model-small-cn 并解压")
            sys.exit(1)

        self.get_logger().info("正在加载离线模型，请稍候...")
        self.model = Model(model_path)
        self.recognizer = KaldiRecognizer(self.model, 16000)
        
        self.p = pyaudio.PyAudio()
        self.stream = self.p.open(format=pyaudio.paInt16, channels=1, rate=16000, input=True, frames_per_buffer=8000)
        self.stream.start_stream()
        
        self.get_logger().info("语音控制已就绪！请说话 (指令: 前进, 后退, 左转, 右转, 停止)...")
        
        # 速度参数
        self.linear_speed = 0.5
        self.angular_speed = 1.0

        # 开始监听循环
        self.listen_loop()

    def listen_loop(self):
        while rclpy.ok():
            try:
                # 读取麦克风数据
                data = self.stream.read(4000, exception_on_overflow=False)
                
                if self.recognizer.AcceptWaveform(data):
                    # 获取识别结果 (JSON格式)
                    result = json.loads(self.recognizer.Result())
                    text = result.get('text', '').replace(' ', '') # 去除空格
                    
                    if text:
                        self.get_logger().info(f"识别内容: {text}")
                        self.process_command(text)
                        
            except KeyboardInterrupt:
                break
            except Exception as e:
                self.get_logger().error(f"发生错误: {e}")

    def process_command(self, text):
        msg = Twist()
        valid_cmd = False

        if "前" in text or "走" in text:
            msg.linear.x = self.linear_speed
            self.get_logger().info(">>> 执行: 前进")
            valid_cmd = True
        elif "后" in text or "退" in text:
            msg.linear.x = -self.linear_speed
            self.get_logger().info(">>> 执行: 后退")
            valid_cmd = True
        elif "左" in text:
            msg.angular.z = self.angular_speed
            self.get_logger().info(">>> 执行: 左转")
            valid_cmd = True
        elif "右" in text:
            msg.angular.z = -self.angular_speed
            self.get_logger().info(">>> 执行: 右转")
            valid_cmd = True
        elif "停" in text:
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.get_logger().info(">>> 执行: 停止")
            valid_cmd = True

        if valid_cmd:
            self.publisher_.publish(msg)

    def __del__(self):
        self.stream.stop_stream()
        self.stream.close()
        self.p.terminate()

def main(args=None):
    rclpy.init(args=args)
    node = VoiceControlNode()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
