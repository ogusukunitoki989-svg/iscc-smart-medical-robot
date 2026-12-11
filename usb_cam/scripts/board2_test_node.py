#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
识别板二【独立测试节点】—— 把检测结果接收 + 停车 + 播报 从 new.py 里抽出来单独测。

作用：不跑整套导航主逻辑(new.py)，单独验证"识别板二 -> 停车 -> 播报"这条链是否通。

与 new.py 里那套逻辑的对应关系：
  board2_callback()              -> 订阅 /car1/board2/result
  check_board2_state_machine()   -> 坐标状态机（x<-0.1 开闸、x由负变正一圈完成）
  _board2_open/_board2_close     -> 发 board2_scan_state 开闸/关闸
  _board2_play_audio()           -> 异步 aplay 播报

三种用法：
  1) 自动坐标触发（默认）：
       rosrun usb_cam board2_test_node.py
     依赖 /amcl_pose 定位，坐标 x<-0.1 自动开摄像头识别，识别到就停车播报。
  2) 一直识别（不依赖定位，手动模拟闸门）：
       rosrun usb_cam board2_test_node.py _auto_trigger:=false
     节点启动即开闸识别，收到结果就播报（用键盘 Ctrl+C 结束）。
  3) 只测播报（不用相机/识别节点）：
       rosrun usb_cam board2_test_node.py _auto_trigger:=false _test_audio_only:=true
     启动后直接播一遍"空闲"+一遍"忙碌等待5秒"验证音频文件是否齐全。
"""

import os
import json
import time
import threading
import subprocess

import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist


class Board2TestNode(object):
    def __init__(self):
        rospy.init_node('board2_test_node', anonymous=False)

        # ---------------- 参数 ----------------
        ns = rospy.get_namespace().strip("/")
        self.robot_name = rospy.get_param('~robot_name', ns if ns else "car1")
        ns_prefix = "/" + self.robot_name + "/"

        self.auto_trigger = bool(rospy.get_param('~auto_trigger', True))     # True=坐标自动触发
        self.test_audio_only = bool(rospy.get_param('~test_audio_only', False))  # 只测播报
        self.audio_dir = rospy.get_param(
            '~audio_dir', '/home/wheeltec/wheeltec_robot/src/tts_make/audio')
        self.BOARD2_TRIGGER_X = float(rospy.get_param('~trigger_x', -0.1))   # x 低于此值开闸
        self.BOARD2_WINDOW = float(rospy.get_param('~window', 8.0))          # 识别窗口超时

        # ---------------- 状态 ----------------
        self.amcl_pose = None
        self.board2_busy = False
        self.board2_wait = 0
        self.board2_checked = False
        self.board2_lock = threading.Lock()

        self.board2_active = False
        self.board2_open_time = 0.0
        self.board2_lap_done = True
        self.board2_waiting_done = False

        # ---------------- ROS 接口 ----------------
        # 订阅识别结果（与 new.py 相同的话题）
        self.board2_sub = rospy.Subscriber(
            ns_prefix + "board2/result", String, self.board2_callback)
        # 发布开闸/关闸信号给 board2_scanner.py（闸门模式）
        self.board2_scan_state_pub = rospy.Publisher(
            ns_prefix + 'board2_scan_state', String, queue_size=5)
        # 停车用
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        # 坐标（自动模式用）
        if self.auto_trigger and not self.test_audio_only:
            self.amcl_pose_sub = rospy.Subscriber(
                "/amcl_pose", PoseWithCovarianceStamped, self.amcl_pose_callback)

        rospy.loginfo("[板二测试] 节点启动 robot=%s auto_trigger=%s test_audio_only=%s",
                      self.robot_name, self.auto_trigger, self.test_audio_only)

        if self.test_audio_only:
            self._run_audio_only_test()
            rospy.loginfo("[板二测试] 播报测试完成，退出")
            return

        if not self.auto_trigger:
            # 手动模式：启动即开闸，一直识别
            self._board2_open()

    # ================= 回调 =================
    def amcl_pose_callback(self, msg):
        self.amcl_pose = msg.pose.pose

    def board2_callback(self, msg):
        """接收识别结果 {"status":"busy","wait_seconds":n} / {"status":"idle"}"""
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        status = data.get("status")
        with self.board2_lock:
            if status == "busy":
                self.board2_busy = True
                self.board2_wait = int(data.get("wait_seconds", 0))
            elif status == "idle":
                self.board2_busy = False
                self.board2_wait = 0
            self.board2_checked = True
        rospy.loginfo("[板二测试] 收到状态: status={}, wait={}s".format(status, self.board2_wait))

    # ================= 闸门控制 =================
    def _board2_open(self):
        if self.board2_active:
            return
        self.board2_active = True
        self.board2_open_time = time.time()
        self.board2_checked = False
        self.board2_waiting_done = False
        try:
            self.board2_scan_state_pub.publish(String(data=json.dumps(
                {"scanning_in_progress": True, "clear_cache": True})))
        except Exception as e:
            rospy.logerr("[板二测试] 开闸失败: {}".format(e))
        rospy.loginfo("[板二测试] 已开闸，开启摄像头识别")

    def _board2_close(self):
        if not self.board2_active:
            return
        self.board2_active = False
        try:
            self.board2_scan_state_pub.publish(String(data=json.dumps(
                {"scanning_in_progress": False, "clear_cache": False})))
        except Exception as e:
            rospy.logerr("[板二测试] 关闸失败: {}".format(e))
        rospy.loginfo("[板二测试] 已关闸")

    # ================= 播报 =================
    def _play_audio(self, status, wait):
        """异步播报：idle->kongxian.wav, busy->manglv_<n>.wav"""
        if status == 'idle':
            fname = 'kongxian.wav'
        else:
            fname = 'manglv_{}.wav'.format(int(wait))
        path = os.path.join(self.audio_dir, fname)
        if not os.path.exists(path):
            rospy.logwarn("[板二测试] 音频不存在: {}".format(path))
            return False
        try:
            subprocess.Popen(['aplay', '-q', path])
            rospy.loginfo("[板二测试] 开始播报(异步): {}".format(fname))
            return True
        except Exception as e:
            rospy.logerr("[板二测试] 播报失败: {}".format(e))
            return False

    def _brake(self, duration=0.5):
        """发零速停车"""
        start = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - start).to_sec() < duration:
            self.cmd_vel_pub.publish(Twist())
            rospy.sleep(0.05)
        self.cmd_vel_pub.publish(Twist())

    # ================= 状态机 =================
    def check_state_machine(self):
        """坐标状态机（自动模式），每帧调用"""
        if self.amcl_pose is None:
            return
        x = self.amcl_pose.position.x

        # 一圈完成：x 由负变正
        if not self.board2_lap_done and x >= 0.0:
            self.board2_lap_done = True
            self._board2_close()
            rospy.loginfo("[板二测试] 坐标由负变正，一圈完成")

        # 开启：x < 阈值 且 上一圈完成 且 未开启
        if x < self.BOARD2_TRIGGER_X and self.board2_lap_done and not self.board2_active:
            self._board2_open()
            self.board2_lap_done = False

        # 处理识别结果
        self._handle_result()

        # 8s 超时
        if self.board2_active and (time.time() - self.board2_open_time) > self.BOARD2_WINDOW:
            rospy.logwarn("[板二测试] 识别窗口超时({}s)，强制关闸".format(self.BOARD2_WINDOW))
            self._board2_close()

    def _handle_result(self):
        """识别结果 -> 停车 + 播报"""
        if self.board2_active and not self.board2_waiting_done:
            with self.board2_lock:
                checked = self.board2_checked
                busy = self.board2_busy
                wait = self.board2_wait

            if checked:
                self.board2_waiting_done = True
                if busy and wait > 0:
                    rospy.loginfo("[板二测试] 化验区忙碌，停车等待 {} 秒".format(wait))
                    self._brake(0.5)
                    self._play_audio('busy', wait)   # 异步播报，与计时并行
                    waited = 0.0
                    while waited < wait and not rospy.is_shutdown():
                        self.cmd_vel_pub.publish(Twist())
                        rospy.sleep(0.1)
                        waited += 0.1
                    self.cmd_vel_pub.publish(Twist())
                    rospy.loginfo("[板二测试] 等待结束（测试模式不重发导航，仅验证停播逻辑）")
                else:
                    rospy.loginfo("[板二测试] 化验区空闲，快速通过")
                    self._play_audio('idle', 0)
                self._board2_close()

    # ================= 主循环 =================
    def run(self):
        if self.test_audio_only:
            return
        rate = rospy.Rate(20)   # 20Hz
        while not rospy.is_shutdown():
            if self.auto_trigger:
                self.check_state_machine()
            else:
                # 手动模式：一直开闸识别，只处理结果
                self._handle_result()
            rate.sleep()

    # ================= 只测播报 =================
    def _run_audio_only_test(self):
        rospy.loginfo("[板二测试] 只测播报：空闲 -> 忙碌5秒")
        self._play_audio('idle', 0)
        rospy.sleep(2.0)
        self._play_audio('busy', 5)


if __name__ == '__main__':
    try:
        node = Board2TestNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
