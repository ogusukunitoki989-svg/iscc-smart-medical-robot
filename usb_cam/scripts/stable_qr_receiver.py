#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import socket
import json
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped

class StableQRReceiver:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", 8887))
        self.sock.settimeout(0.5)

        self.result_pub = rospy.Publisher("/erweima_shibie/result", String, queue_size=10)
        self.scan_state_sub = rospy.Subscriber("/scan_state", String, self.scan_state_callback, queue_size=5)

        self.last_published = None
        self.is_scanning = False
        self.amcl_sub = rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.amcl_callback)

    def amcl_callback(self, msg):
        pass

    def scan_state_callback(self, msg):
        try:
            data = json.loads(msg.data)
            
            if data.get("clear_cache", False):
                self.last_published = None
                rospy.logwarn("🧹 已清空上一轮视觉缓存，等待全新画面！")

            self.is_scanning = data.get("scanning_in_progress", False)

            if self.is_scanning:
                if self.last_published is not None:
                    self.result_pub.publish(String(data=self.last_published))
                    rospy.loginfo("🚀 秒传缓存数据: {}".format(self.last_published))
                    self.is_scanning = False
                else:
                    rospy.loginfo("⏳ 缓存已清空，正在捕捉全新画面...")
        except Exception as e:
            pass

    def run(self):
        rospy.loginfo("✅ 独立视觉接收节点已启动，监听 UDP 8887...")
        while not rospy.is_shutdown():
            try:
                data, addr = self.sock.recvfrom(4096)
                raw_str = data.decode('utf-8').strip()
                
                try:
                    qr_list = json.loads(raw_str)
                except ValueError:
                    continue

                if isinstance(qr_list, list) and len(qr_list) > 0:
                    result_json = json.dumps(qr_list)
                    
                    if result_json != self.last_published:
                        if "IDLE" in qr_list or "BUSY" in qr_list:
                            rospy.logwarn("🏥 捕获化验区最新状态: {}".format(result_json))
                        else:
                            rospy.loginfo("📥 捕获最新药盒任务: {}".format(result_json))
                            
                        self.last_published = result_json

                    if self.is_scanning:
                        self.result_pub.publish(String(data=self.last_published))
                        rospy.loginfo("⚡ 实时转发任务: {}".format(self.last_published))
                        self.is_scanning = False 
                        
            except socket.timeout:
                pass

if __name__ == "__main__":
    rospy.init_node("stable_qr_receiver")
    node = StableQRReceiver()
    node.run()