#!/usr/bin/env python
# -*- coding: utf-8 -*-
# 板一识别实时查看器（独立节点，不改动任何现有进程的行为）
#   NoMachine 里单独起：  rosrun usb_cam qr_viewer.py
# 订阅（全部只读）：
#   <ns>/camera/image_raw        常开画面（闸门关着也看得到）
#   <ns>/qr_result_image         开窗期 qr_scanner 亲手画的标注图（框/标签/十字线/boxes=N）
#   <ns>/qr_status               全流程状态 JSON（闸门/测光/投票/逐码判定/发布/干扰记账）
#   <ns>/erweima_shibie/result   发布原文
# 按键：q 退出 / s 存截图到 ~/qr_view_*.png / f 全屏切换
# 环境变量（自检用）：QR_VIEWER_HEADLESS=1 不弹窗、把合成帧存到 QR_VIEWER_OUT 前缀
import os
import time
import json
import threading

import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String

GREEN = (0, 200, 0)
RED = (0, 0, 255)
YELLOW = (0, 220, 255)
WHITE = (255, 255, 255)
GRAY = (170, 170, 170)
FONT = cv2.FONT_HERSHEY_SIMPLEX


class Viewer(object):
    def __init__(self):
        rospy.init_node("qr_viewer", anonymous=True)
        self.bridge = CvBridge()
        self.raw = None
        self.raw_ts = 0.0
        self.dbg = None
        self.dbg_ts = 0.0
        self.status = None
        self.status_ts = 0.0
        self.result = None
        self.result_ts = 0.0
        ns = rospy.get_param("~ns", "car1")
        p = "/" + ns.strip("/") + "/"
        rospy.Subscriber(p + "camera/image_raw", Image, self.cb_raw, queue_size=1)
        rospy.Subscriber(p + "qr_result_image", Image, self.cb_dbg, queue_size=1)
        rospy.Subscriber(p + "qr_status", String, self.cb_status, queue_size=5)
        rospy.Subscriber(p + "erweima_shibie/result", String, self.cb_result, queue_size=5)
        self.headless = os.environ.get("QR_VIEWER_HEADLESS", "") == "1"
        self.out_prefix = os.environ.get("QR_VIEWER_OUT", "/home/wheeltec/tmp_demo/viewer_")
        self.out_n = int(os.environ.get("QR_VIEWER_N", "60"))
        self.saved = 0
        self.full = False
        if not self.headless:
            cv2.namedWindow("QR1 viewer (q=quit s=save f=full)", cv2.WINDOW_AUTOSIZE)

    def cb_raw(self, msg):
        try:
            self.raw = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.raw_ts = time.time()
        except Exception:
            pass

    def cb_dbg(self, msg):
        try:
            self.dbg = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.dbg_ts = time.time()
        except Exception:
            pass

    def cb_status(self, msg):
        try:
            self.status = json.loads(msg.data)
            self.status_ts = time.time()
        except Exception:
            pass

    def cb_result(self, msg):
        self.result = msg.data
        self.result_ts = time.time()

    def compose(self):
        now = time.time()
        st = self.status if (self.status and now - self.status_ts < 2.0) else None
        gate = bool(st and st.get("gate"))
        base = None
        if gate and self.dbg is not None and now - self.dbg_ts < 0.6:
            base = self.dbg.copy()
        elif self.raw is not None and now - self.raw_ts < 2.0:
            base = self.raw.copy()
        if base is None:
            base = np.zeros((480, 640, 3), dtype="uint8")
            cv2.putText(base, "WAITING FOR CAMERA...", (180, 240), FONT, 0.7, GRAY, 2)
            return base
        h, w = base.shape[:2]

        # 顶部 HUD 黑条（近不透明，避免板面内容透上来糊字）
        base[0:108, 0:w] = (20, 20, 22)

        if st is None:
            cv2.putText(base, "NO qr_status (qr_scanner old / not running)", (8, 20), FONT, 0.55, YELLOW, 1)
            cv2.putText(base, "raw view only", (8, 44), FONT, 0.5, GRAY, 1)
            return base

        if gate:
            gtxt = "GATE: OPEN age=%.1fs" % st.get("gate_age", 0.0)
        else:
            gtxt = "GATE: CLOSED (idle view)"
        if st.get("metering"):
            mtxt = "METER: exp=%s step=%s/4" % (st.get("gov_exp"), st.get("gov_steps"))
        elif st.get("gov_exp"):
            mtxt = "EXP: manual %s" % st.get("gov_exp")
        else:
            mtxt = "EXP: auto"
        cv2.putText(base, "%s | %s" % (gtxt, mtxt), (8, 22), FONT, 0.55, WHITE, 1)

        vote = st.get("vote") or []
        if vote:
            v0 = vote[0]
            vtxt = "VOTE: %s %d/5" % (v0[0], v0[1])
            if len(vote) > 1:
                vtxt += "  | 2nd: %s %d/5" % (vote[1][0], vote[1][1])
        else:
            vtxt = "VOTE: - (no stable set yet)"
        cv2.putText(base, vtxt, (8, 46), FONT, 0.55, WHITE, 1)

        lp = st.get("last_pub")
        if lp:
            ptxt = "PUB: %s  %.1fs ago" % (json.dumps(lp), st.get("last_pub_age") or 0.0)
        else:
            ptxt = "PUB: - (nothing published yet)"
        itf = st.get("interf") or []
        if itf:
            ptxt += "  | INTERF: %s" % json.dumps(itf)
        cv2.putText(base, ptxt, (8, 70), FONT, 0.55, WHITE, 1)

        # 逐码四步判定（本帧）：放底部并加底衬，避免压到标注图的码标签
        detail = st.get("detail") or []
        if detail:
            n = min(len(detail), 6)
            y0 = h - 12 - 20 * (n - 1)
            base[y0 - 18:h - 2, 0:470] = (25, 25, 28)
            y = y0
            for d in detail[:6]:
                ok = "Y" if d.get("utf8") else "N"
                lg = "Y" if d.get("legal") else "N"
                line = "[%s] utf8=%s legal=%s -> %s" % (d.get("pos"), ok, lg, d.get("name"))
                cv2.putText(base, line, (8, y), FONT, 0.52, (0, 255, 0) if d.get("legal") else (60, 60, 255), 1)
                y += 20
        if not gate:
            cv2.putText(base, "gate closed: showing raw camera", (8, 126), FONT, 0.5, GRAY, 1)
        return base

    def run(self):
        t = threading.Thread(target=rospy.spin)
        t.setDaemon(True)
        t.start()
        rate = rospy.Rate(15)
        while not rospy.is_shutdown():
            frame = self.compose()
            if self.headless:
                if self.saved < self.out_n:
                    cv2.imwrite("%s%03d.png" % (self.out_prefix, self.saved), frame)
                    self.saved += 1
                else:
                    break
            else:
                cv2.imshow("QR1 viewer (q=quit s=save f=full)", frame)
                k = cv2.waitKey(1) & 0xFF
                if k == ord("q"):
                    break
                elif k == ord("s"):
                    path = os.path.expanduser("~/qr_view_%d.png" % int(time.time()))
                    cv2.imwrite(path, frame)
                    rospy.loginfo("saved %s" % path)
                elif k == ord("f"):
                    self.full = not self.full
                    cv2.namedWindow("QR1 viewer (q=quit s=save f=full)", cv2.WINDOW_NORMAL)
                    if self.full:
                        cv2.setWindowProperty("QR1 viewer (q=quit s=save f=full)",
                                              cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
                    else:
                        cv2.setWindowProperty("QR1 viewer (q=quit s=save f=full)",
                                              cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_NORMAL)
            rate.sleep()
        if not self.headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    Viewer().run()