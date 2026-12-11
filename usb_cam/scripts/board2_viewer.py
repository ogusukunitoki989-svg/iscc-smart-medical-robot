#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
识别板二实时查看器：并排显示 原始相机画面 + 检测标注画面

用法（车上执行，需要图形界面，NoMachine/显示器均可）：
  rosrun usb_cam board2_viewer.py
或带参数：
  rosrun usb_cam board2_viewer.py _image_topic:=/car1/camera/image_raw _debug_topic:=/car1/board2/debug_image

按键：
  q / ESC  退出
  s        截图保存到 /tmp/board2_viewer_时间戳.png
"""

import os
import time

import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


class Board2Viewer(object):
    def __init__(self):
        rospy.init_node('board2_viewer', anonymous=True)
        self.bridge = CvBridge()

        self.image_topic = rospy.get_param('~image_topic', '/car1/camera/image_raw')
        self.debug_topic = rospy.get_param('~debug_topic', '/car1/board2/debug_image')
        self.window = 'Board2 Viewer (q=quit s=snapshot)'
        self.latest_raw = None
        self.latest_dbg = None
        self.got_raw = False
        self.got_dbg = False

        rospy.Subscriber(self.image_topic, Image, self.raw_cb, queue_size=1)
        rospy.Subscriber(self.debug_topic, Image, self.dbg_cb, queue_size=1)

        rospy.loginfo("[Viewer] 原始画面: %s | 标注画面: %s", self.image_topic, self.debug_topic)
        rospy.loginfo("[Viewer] 若窗口空白请确认话题有数据: rostopic hz %s", self.debug_topic)

    def raw_cb(self, msg):
        try:
            self.latest_raw = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.got_raw = True
        except Exception:
            pass

    def dbg_cb(self, msg):
        try:
            self.latest_dbg = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.got_dbg = True
        except Exception:
            pass

    @staticmethod
    def label_panel(height, width, text1, text2, color_ok=(0, 0, 0), color_bad=(0, 0, 255)):
        """顶部状态条：显示两路话题是否收到数据"""
        panel = np.full((28, width, 3), 255, dtype=np.uint8)
        cv2.putText(panel, text1, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color_ok if True else color_bad, 1)
        cv2.putText(panel, text2, (width // 2 + 8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color_ok if True else color_bad, 1)
        return panel

    def run(self):
        rate = rospy.Rate(15)
        cv2.namedWindow(self.window, cv2.WINDOW_AUTOSIZE)
        while not rospy.is_shutdown():
            raw = self.latest_raw
            dbg = self.latest_dbg

            if raw is None and dbg is None:
                # 还没收到任何画面：黑屏提示
                wait = np.zeros((480, 1280, 3), dtype=np.uint8)
                cv2.putText(wait, 'Waiting for image topics...', (450, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                cv2.imshow(self.window, wait)
                if cv2.waitKey(30) in (ord('q'), 27):
                    break
                rate.sleep()
                continue

            # 缺哪一路就用另一路/占位补齐，保证画面尺寸一致
            if raw is None:
                raw = dbg.copy() if dbg is not None else None
            if dbg is None:
                dbg = raw.copy() if raw is not None else None
            if raw is None:
                continue

            h, w = raw.shape[:2]
            if dbg.shape[:2] != (h, w):
                dbg = cv2.resize(dbg, (w, h))

            top = self.label_panel(h, w * 2,
                                   'RAW ' + ('OK' if self.got_raw else 'NO DATA'),
                                   'DEBUG ' + ('OK' if self.got_dbg else 'NO DATA'))
            canvas = np.vstack([top, np.hstack([raw, dbg])])
            cv2.imshow(self.window, canvas)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            elif key == ord('s'):
                path = '/tmp/board2_viewer_%d.png' % int(time.time())
                cv2.imwrite(path, canvas)
                rospy.loginfo("[Viewer] 截图已保存: %s", path)
            rate.sleep()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        Board2Viewer().run()
    except rospy.ROSInterruptException:
        pass
