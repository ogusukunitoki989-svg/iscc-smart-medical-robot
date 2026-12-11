#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import socket
import json
import threading
import time
import math
import re  
from collections import OrderedDict  # 【维持】：引入有序字典
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String

class RefereeCommunicator:
    def __init__(self):
        rospy.init_node('referee_communicator', anonymous=True)
        
        # --- 参数配置 ---
        self.server_ip = rospy.get_param('~server_ip', '192.168.46.46') 
        self.server_port = rospy.get_param('~server_port', 8888) 
        self.robot_id = str(rospy.get_param('~robot_id', "1"))   
        
        self.tolerance = rospy.get_param('~tolerance', 0.25) 
        
        # --- 状态变量 ---
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_speed = 0.0
        
        self.received_pose = False
        self.received_odom = False
        
        self.qr_dict = {} 
        self.current_nav_task = "0"  # 【新增】：用于缓存主函数发出的当前具体任务名
        self.cv2_result = "NONE-0"  
        self.cv1_result = "WAIT-0"   # 识别板二（化验区状态）：WAIT-0=空闲/未识别，WAIT-n=忙碌需等 n 秒
        
        self.stations = {
            "A": (0.700, 2.550),
            "B": (1.501, 3.050),
            "C": (1.420, 2.060),
            "1": (-1.584, 2.530),
            "2": (-0.830, 1.820),
            "3": (-1.615, 1.580),
            "4": (-0.807, 0.980)
        }

        # 【核心新增】：建立主函数任务名与裁判系统要求的 CV2 格式的完美映射
        self.task_cv2_map = {
            "A1": "A-1", "A3": "A-3", "A2": "A-2", "A4": "A-4",
            "B1": "B-1", "B3": "B-3", "B2": "B-2", "B4": "B-4",
            "C1": "C-1", "C3": "C-3", "C2": "C-2", "C4": "C-4",
            "AB1": "AB-1", "AB3": "AB-3", "AB2": "AB-2", "AB4": "AB-4",
            "BC1": "BC-1", "BC3": "BC-3", "BC2": "BC-2", "BC4": "BC-4",
            "AC1": "AC-1", "AC3": "AC-3", "AC2": "AC-2", "AC4": "AC-4",
            "ABC1": "ABC-1", "ABC3": "ABC-3", "ABC2": "ABC-2", "ABC4": "ABC-4"
        }

        # --- TCP Socket ---
        self.sock = None
        self.connected = False
        self.lock = threading.Lock()
        
        # --- ROS 订阅 ---
        pose_topic = rospy.get_param('~pose_topic', "/amcl_pose")
        odom_topic = rospy.get_param('~odom_topic', "/odom")
        
        rospy.Subscriber(pose_topic, PoseWithCovarianceStamped, self.amcl_callback)
        rospy.Subscriber(odom_topic, Odometry, self.odom_callback)
        
        # 【🚨核心修改】：将原有的全局话题名变更为带车号前缀的局部话题
        rospy.Subscriber("/car1/erweima_shibie/result", String, self.qr_callback)
        rospy.Subscriber("/car1/state", String, self.nav_state_callback)  # 直接拉取主函数的心跳状态
        rospy.Subscriber("/car1/board2/result", String, self.board2_callback)

        self.comm_thread = threading.Thread(target=self.tcp_loop)
        self.comm_thread.daemon = True
        self.comm_thread.start()
        
        rospy.loginfo("[RefereeComm] 节点启动！成功对齐 /car1/ 相关数据话题")

    def amcl_callback(self, msg):
        with self.lock:
            self.current_x = msg.pose.pose.position.x
            self.current_y = msg.pose.pose.position.y
            self.received_pose = True

    def odom_callback(self, msg):
        with self.lock:
            self.current_speed = msg.twist.twist.linear.x
            self.received_odom = True

    def nav_state_callback(self, msg):
        """【核心新增】：接收主函数发出的状态，精准提取当前跑的目标任务项"""
        try:
            state_data = json.loads(msg.data)
            task_info = state_data.get("task_info", "")
            with self.lock:
                if task_info:
                    self.current_nav_task = str(task_info)
                else:
                    self.current_nav_task = "0"
        except Exception as e:
            pass

    def qr_callback(self, msg):
        try:
            data_list = json.loads(msg.data)
            if data_list:
                with self.lock:
                    for qr in data_list:
                        match = re.match(r"([A-Z]+)(\d+)", qr)
                        if match:
                            letters = match.group(1)
                            num = match.group(2)
                            self.qr_dict[num] = "{}-{}".format(letters, num)
        except Exception as e:
            rospy.logwarn("二维码解析失败: {}".format(e))

    def board2_callback(self, msg):
        """识别板二结果 -> CV1。节点契约: {"ok":true,"state":"busy","n":7} /
        {"ok":true,"state":"idle","n":0} / {"ok":false,"reason":"..."}
        CV1 沿用本文件原有的 WAIT-n 记法：忙碌=WAIT-n，空闲或识别失败=WAIT-0。"""
        try:
            data = json.loads(msg.data)
        except Exception as e:
            rospy.logwarn("[RefereeComm] 板二结果解析失败: {}".format(e))
            return
        if not data.get("ok", False):
            rospy.logwarn("[RefereeComm] 板二识别失败: {}".format(data.get("reason")))
            return
        state = data.get("state")
        if state == "busy":
            value = "WAIT-{}".format(max(0, int(data.get("n", 0) or 0)))
        elif state == "idle":
            value = "WAIT-0"
        else:
            rospy.logwarn("[RefereeComm] 板二结果 state 无法识别: {}".format(msg.data))
            return
        with self.lock:
            old = self.cv1_result
            self.cv1_result = value
        if old != value:
            rospy.loginfo("[RefereeComm] CV1 已更新: {} -> {}".format(old, value))

    def get_current_task_zone(self):
        for zone, (px, py) in self.stations.items():
            dist = math.hypot(self.current_x - px, self.current_y - py)
            if dist <= self.tolerance:
                return zone
        return "0"

    def connect_to_server(self):
        while not rospy.is_shutdown():
            try:
                self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.sock.settimeout(5.0) 
                self.sock.connect((self.server_ip, self.server_port))
                
                self.sock.setblocking(0) 
                
                self.connected = True
                rospy.loginfo("[RefereeComm] 成功连接到裁判系统！")
                return
            except Exception as e:
                rospy.logwarn("[RefereeComm] 连接失败，重试中... ({})".format(e))
                time.sleep(3.0) 

    def tcp_loop(self):
        rate = rospy.Rate(1.0) 
        while not rospy.is_shutdown():
            if not self.connected:
                self.connect_to_server()
                continue
            
            with self.lock:
                current_zone = self.get_current_task_zone()
                
                # 【🚨核心修改】：放弃极易失败的纯距离区域推导，直接用主函数的任务代号直接决定 CV2
                if self.current_nav_task in self.task_cv2_map:
                    self.cv2_result = self.task_cv2_map[self.current_nav_task]
                else:
                    # 备用容错：如果主函数心跳丢失，根据物理区域和扫码缓存兜底
                    if current_zone in ["1", "2", "3", "4"] and current_zone in self.qr_dict:
                        self.cv2_result = self.qr_dict[current_zone]
                    else:
                        self.cv2_result = "NONE-0"
                    
                # 【保持不变】：强制按照特定顺序组装字典
                payload = OrderedDict()
                payload["id"] = self.robot_id
                payload["speed"] = round(self.current_speed, 2)
                payload["odom"] = [round(self.current_x, 2), round(self.current_y, 2)]
                payload["task"] = current_zone if current_zone != "" else "0"
                payload["CV1"] = self.cv1_result
                payload["CV2"] = self.cv2_result if self.cv2_result != "" else "NONE-0"
            
            # 【保持不变】：separators=(',', ':') 能够去掉冒号和逗号后面的多余空格
            json_str = json.dumps(payload, separators=(',', ':')) + "\n"
            
            try:
                self.sock.sendall(json_str.encode('utf-8'))
                rospy.logwarn(">>> 发送成功: {}".format(json_str.strip()))
            except socket.error as e:
                rospy.logerr("[RefereeComm] 发送数据失败: {}".format(e))
                self.connected = False
                if self.sock:
                    self.sock.close()
            
            rate.sleep()

if __name__ == '__main__':
    try:
        rc = RefereeCommunicator()
        rospy.spin()
    except rospy.ROSInterruptException:
        if 'rc' in locals() and rc.sock:
            rc.sock.close()