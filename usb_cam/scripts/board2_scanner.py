#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
识别板二识别节点（化验区状态：空闲 / 忙碌需等待 n 秒）

思路（复用识别板一 qr_scanner.py 的工程套路）：
  1. 定位屏幕外框（大黑框矩形），裁剪 ROI
  2. 取 ROI 下半行（第二行文字："请快速通过" 或 "需等待8秒"）
  3. Otsu 二值化 -> 连通域 -> 按宽高比筛出"窄高"的数字字符（汉字块接近正方形被滤掉）
  4. 每个字符归一化后与本地模板(0-9 png)做余弦相似度匹配
  5. 组合成数字并校验 5~10；连续 vote_frames 帧一致才发布（多帧防抖）
  6. 发布 board2/result（car1 命名空间下即 /car1/board2/result）:
       {"status":"busy","wait_seconds":8}  或  {"status":"idle","wait_seconds":0}
     播报由主控 new.py 在停车后触发，本节点只发布结果，不再 aplay。

模板制作（一次性）：
  1) roslaunch usb_cam board2.launch save_dir:=/tmp/board2_candidates
     节点自动把疑似数字字符截图存盘
  2) 人工挑选清晰样本，改名为 0.png ~ 9.png 放进 templates_dir
     （数字范围 5-10，至少需要 0 1 5 6 7 8 9）
  3) 重启节点即完成识别闭环
"""

import os
import json
import time

import rospy
import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from std_msgs.msg import String


def makedirs(path):
    try:
        os.makedirs(path)
    except OSError:
        pass


class Board2Scanner(object):
    def __init__(self):
        rospy.init_node('board2_scanner', anonymous=False)
        self.bridge = CvBridge()

        # ---------------- 参数 ----------------
        self.image_topic    = rospy.get_param('~image_topic', 'camera/image_raw')
        self.result_topic   = rospy.get_param('~result_topic', 'board2/result')
        self.debug_topic    = rospy.get_param('~debug_topic', 'board2/debug_image')
        self.templates_dir  = rospy.get_param('~templates_dir', '')
        self.audio_dir      = rospy.get_param(
            '~audio_dir', '/home/wheeltec/wheeltec_robot/src/turn_on_wheeltec_robot/audio')
        self.save_dir       = rospy.get_param('~save_dir', '')        # 采集候选字符，用于制作模板
        self.min_score      = float(rospy.get_param('~min_score', 0.55))   # 模板匹配置信度阈值
        self.vote_frames    = int(rospy.get_param('~vote_frames', 3))      # 防抖帧数
        self.repub_interval = float(rospy.get_param('~repub_interval', 20.0))  # 同结果重复播报间隔(s)
        self.triggered      = bool(rospy.get_param('~triggered', False))    # True: 由闸门话题触发
        self.state_topic    = rospy.get_param('~state_topic', 'board2_state')  # 主控发的开闸话题
        self.decide_timeout = float(rospy.get_param('~decide_timeout', 3.0))   # 开闸后最迟给出结果的秒数
        self.debug          = bool(rospy.get_param('~debug', True))
        self.tpl_size       = (32, 48)      # 字符归一化尺寸 w x h
        self.process_interval = 0.1         # 最小处理间隔(s)，约 10fps 足够
        # 清晰度闸门：车未停稳/运动模糊的帧直接跳过（拉普拉斯方差），
        # 不消耗投票也不触发 no_answer；停稳后的清晰帧 0.7s 内即可收敛
        self.min_sharpness  = float(rospy.get_param('~min_sharpness', 20.0))

        if self.save_dir:
            makedirs(self.save_dir)
            rospy.loginfo("[Board2] 候选采集模式开启：字符截图将保存到 %s", self.save_dir)

        self.templates = self.load_templates()
        if not self.templates and not self.save_dir:
            rospy.logwarn("[Board2] 未找到数字模板且未开启采集模式，"
                          "将只能发布 unknown。请先用 save_dir 采集并制作模板！")

        # ---------------- 状态 ----------------
        self.scanning = not self.triggered
        self.one_shot = self.triggered   # 触发式下一轮只答一次，答完自关闸
        self.deadline = 0.0              # 本轮必须给出结果的截止时刻(墙钟)
        self.recent = []                 # 防抖窗口
        self.last_announce_key = None    # 上次播报 (status, num)
        self.last_announce_time = 0.0
        self.last_process_time = 0.0
        self.last_save_time = 0.0
        self.last_box = None             # \u4e0a\u6b21\u6210\u529f\u5b9a\u4f4d\u7684\u5c4f\u5e55\u4f4d\u7f6e\uff0c\u68c0\u6d4b\u5931\u8d25\u65f6\u515c\u5e95

        # ---------------- ROS 接口 ----------------
        # 相对话题名，放进 car1 命名空间后即 /car1/camera/image_raw、/car1/board2/result
        self.image_sub = rospy.Subscriber(self.image_topic, Image, self.callback, queue_size=1)
        self.result_pub = rospy.Publisher(self.result_topic, String, queue_size=10)
        self.debug_pub = rospy.Publisher(self.debug_topic, Image, queue_size=5)
        if self.triggered:
            # 独立闸门话题，避免和识别板一(qr_scanner)共用 scan_state 互相干扰
            rospy.Subscriber(self.state_topic, String, self.scan_state_callback)
            rospy.loginfo("[Board2] 闸门触发模式：等待 %s 开闸", self.state_topic)

        rospy.loginfo("[Board2] 识别板二节点已启动 image=%s -> result=%s, 模板数=%d",
                      self.image_topic, self.result_topic, len(self.templates))

    # ================= 模板 =================
    def load_templates(self):
        """加载 0-9 模板，文件名即字符：0.png 1.png ... 9.png"""
        tpl = {}
        if not self.templates_dir or not os.path.isdir(self.templates_dir):
            return tpl
        for fn in sorted(os.listdir(self.templates_dir)):
            if not fn.lower().endswith('.png'):
                continue
            ch = os.path.splitext(fn)[0]
            if not ch.isdigit():
                continue
            img = cv2.imread(os.path.join(self.templates_dir, fn), 0)
            if img is None:
                continue
            v = self.normalize_char(img)
            if v is not None:
                tpl[ch] = v
        rospy.loginfo("[Board2] 已加载模板: %s", sorted(tpl.keys()))
        return tpl

    def normalize_char(self, gray_crop):
        """灰度字符图 -> 白字黑底 -> 取最大连通域裁剪 -> 缩放 -> 归一化向量（余弦相似度用）"""
        if gray_crop is None or gray_crop.size == 0:
            return None
        try:
            _, bw = cv2.threshold(gray_crop, 0, 255,
                                  cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        except cv2.error:
            return None
        n, labels, stats, _ = cv2.connectedComponentsWithStats(bw, 8)
        if n <= 1:
            return None
        best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        x, y, w, h, area = stats[best]
        if area < 20 or w < 2 or h < 4:
            return None
        crop = bw[int(y):int(y + h), int(x):int(x + w)]
        crop = cv2.resize(crop, self.tpl_size, interpolation=cv2.INTER_AREA)
        v = crop.astype(np.float32) / 255.0
        v -= v.mean()
        nv = np.linalg.norm(v)
        if nv < 1e-6:
            return None
        return v / nv

    def classify(self, crop):
        """返回 (最相似字符, 分数)；分数低于 min_score 返回 (None, score)"""
        if not self.templates:
            return None, 0.0
        v = self.normalize_char(crop)
        if v is None:
            return None, 0.0
        best_ch, best_s = None, 0.0
        for ch, vec in self.templates.items():
            s = float(np.sum(v * vec))
            if s > best_s:
                best_ch, best_s = ch, s
        if best_s >= self.min_score:
            return best_ch, best_s
        return None, best_s

    # ================= 主流程 =================
    def scan_state_callback(self, msg):
        """闸门模式：与 qr_scanner 相同的 scan_state 协议"""
        try:
            data = json.loads(msg.data)
            if data.get("clear_cache", False):
                self.recent = []
            was_scanning = self.scanning
            self.scanning = bool(data.get("scanning_in_progress", False))
            if self.scanning and not was_scanning:
                # 只在"关->开"跳变上武装本轮：否则主控持续重发触发会把 deadline
                # 一路往后推，节点一帧结果都发不出去（台架 5Hz 重发时踩过）
                self.recent = []
                # 每次开闸都要保证回答一次：去重只在同一轮内有效；
                # deadline 到点仍无决策就回 ok=false，让主控的兜底策略生效
                self.last_announce_key = None
                self.deadline = time.time() + self.decide_timeout
        except Exception as e:
            rospy.logerr("[Board2] 解析 scan_state 失败: {}".format(e))

    def callback(self, data):
        if not self.scanning:
            return
        now = time.time()
        if now - self.last_process_time < self.process_interval:
            return
        self.last_process_time = now

        try:
            frame = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError:
            return

        # 清晰度闸门：模糊帧跳过（2026-10-08 失败帧实为车动时的斜向拖影）
        sharp = float(cv2.Laplacian(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY),
                                    cv2.CV_64F).var())
        if sharp < self.min_sharpness:
            rospy.loginfo_throttle(2.0, "[Board2] 画面模糊(sharp=%.0f<%.0f)，等停稳再识别"
                                   % (sharp, self.min_sharpness))
            return

        box = self.find_screen(frame)
        if box is None:
            if self.last_box is not None:
                rospy.loginfo_throttle(3.0, "[Board2] find_screen \u672a\u547d\u4e2d\uff0c\u4f7f\u7528\u7f13\u5b58\u4f4d\u7f6e\u7ee7\u7eed\u8bc6\u522b")
                box = self.last_box
            else:
                self.no_answer('no_screen')
                self.publish_debug(frame, None, None, 0, 0)
                if self.save_dir and now - self.last_save_time > 2.0:
                    try:
                        cv2.imwrite(os.path.join(self.save_dir, "noscreen_%d.png" % int(now * 1000)), frame)
                        self.last_save_time = now
                    except Exception:
                        pass
                return
        else:
            self.last_box = box
        x, y, w, h = box
        roi = frame[y:y + h, x:x + w]

        # 第二行文字：按行投影取候选文字带，从最下面一条往上逐条尝试。
        # 2026-10-08 失败帧：斜向条纹(运动拖影/屏边)也会形成"够高"的带，
        # 只取最低一条就会捡到伪带；解不出结果就换上一条真文字带。
        bands = self.pick_digit_line(roi)
        line = gray = bw = None
        boxes, parts, number = [], [], None
        scale, ly0 = 1.0, 0
        for (by0, by1) in bands:
            cand_line = roi[by0:by1, :]
            if cand_line.size == 0:
                continue
            cand_scale = 1.0
            if cand_line.shape[0] < 80:
                cand_scale = 80.0 / cand_line.shape[0]
                cand_line = cv2.resize(cand_line, (int(cand_line.shape[1] * cand_scale), 80),
                                       interpolation=cv2.INTER_CUBIC)
            cand_gray = cv2.cvtColor(cand_line, cv2.COLOR_BGR2GRAY)
            # 逆光/侧光下 Otsu 直接切坏字，先 CLAHE 拉平局部对比度
            cand_gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(cand_gray)
            _, cand_bw = cv2.threshold(cand_gray, 0, 255,
                                       cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
            cand_ink = cv2.countNonZero(cand_bw) / float(cand_bw.size)
            if cand_ink < 0.02 or cand_ink > 0.65:
                continue
            cand_boxes = self.extract_digit_boxes(cand_bw)
            if not cand_boxes:
                continue
            cand_number, cand_parts = self.read_number(cand_boxes, cand_gray)
            line, scale, ly0 = cand_line, cand_scale, by0
            gray, bw, boxes, parts, number = \
                cand_gray, cand_bw, cand_boxes, cand_parts, cand_number
            if number is not None or not cand_parts:
                # 数字已成，或块全是汉字(idle) —— 这条带能下结论
                break
        if line is None:
            self.no_answer('no_line')
            self.publish_debug(frame, box, [], x, y, 1.0)
            if self.save_dir and bands and now - self.last_save_time > 2.0:
                try:
                    cv2.imwrite(os.path.join(self.save_dir,
                                             "noband_%d.png" % int(now * 1000)), frame)
                    self.last_save_time = now
                except Exception:
                    pass
            return

        if self.save_dir and boxes and now - self.last_save_time > 2.0:
            self.save_candidates(boxes, gray, line)
            self.last_save_time = now

        if self.debug:
            info = "{}".format([(p[1], round(p[2], 2)) for p in parts])
            rospy.loginfo_throttle(2.0, "[Board2] 文字块 {} 个, 数字匹配: {}".format(len(boxes), info))

        # 判定：
        #   读到合法数字        -> busy
        #   有文字但无数字匹配   -> idle（如"请快速通过"）
        #   有数字匹配但组合非法 -> 暂不下结论，等满 vote 帧
        #   行内没有任何文字块   -> 暂不下结论；到 deadline 回 ok=false
        if number is not None:
            result = number
        elif not parts:
            result = 'idle' if boxes else None
        else:
            result = None

        stable = self.vote(result)
        if stable is not None:
            if stable == 'idle':
                self.announce('idle', None)
            else:
                self.announce('busy', stable)
        else:
            self.no_answer('no_boxes' if not boxes else 'no_decision')

        self.publish_debug(frame, box, parts, x, y + ly0, scale)

    def pick_digit_line(self, roi):
        """在定位框内找候选"文字带"，返回 [(y0, y1), ...] 按从下往上排序（可能多条）。
        版式是上行"化验区空闲中/忙碌中"、下行"请快速通过/需等待n秒"，卡片上下还各印一条
        黑色横线。固定比例 0.52h 在框稍有偏移时会切进汉字里（实测 4 帧中 3 帧因此把忙碌
        板判成 idle），所以改成按行投影取"够高"的文字带，扁横线自然被排除。
        返回全部候选带（含垫高），由调用方逐条尝试——斜向条纹也会形成够高的带。"""
        H, W = roi.shape[:2]
        if H < 8 or W < 8:
            return []
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
        _, bw = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        # 只用中间 70% 宽度做投影：框常带进左/右一条蓝边或暗背景，会让整列都"有墨"
        cols = bw[:, int(W * 0.15):max(int(W * 0.85), int(W * 0.15) + 4)]
        if cols.shape[1] < 8:
            cols = bw
        prof = cols.sum(axis=1) / 255.0
        thr = max(2.0, cols.shape[1] * 0.03)
        bands, in_band, start = [], False, 0
        for i, v in enumerate(prof):
            if v > thr and not in_band:
                start, in_band = i, True
            elif v <= thr and in_band:
                bands.append((start, i))
                in_band = False
        if in_band:
            bands.append((start, H))
        tall = [b for b in bands if b[1] - b[0] >= max(8, int(H * 0.08))]
        out = []
        for y0, y1 in tall:
            pad = max(2, int((y1 - y0) * 0.15))
            out.append((max(0, y0 - pad), min(H, y1 + pad)))
        out.reverse()
        return out

    def find_screen(self, frame):
        """定位屏幕/卡片，返回 (x, y, w, h) 或 None。
        Pass0a/0b: 绝对亮阈值 + 腐蚀断连 —— 现场实测（手持白卡片贴在蓝色挡板前）：
                   卡片与挡板/白衬衫在全局 Otsu 下连成一整块并贴边，8/8 帧被"贴边"判据拒掉；
                   改成"绝对阈值 190/170 + 5x5 腐蚀两次"后 8/8 帧稳定命中(fill>=0.73)。
        Pass1: 白底黑字屏 -> 全局 Otsu 找亮白矩形（保留，兼容真显示屏）
        Pass2: 退回深色外框 -> 内缩 12% 去掉边框/底座"""
        H, W = frame.shape[:2]
        img_area = H * W
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        erode_k = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))

        def pick_rect(bw, min_frac):
            cnts = cv2.findContours(bw, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cnts = cnts[0] if len(cnts) == 2 else cnts[1]
            best, best_area = None, 0
            for c in cnts:
                a = cv2.contourArea(c)
                if not (img_area * min_frac <= a <= img_area * 0.75):
                    continue
                bx, by, bw_, bh_ = cv2.boundingRect(c)
                # 贴着画面边缘的大块 = 屏幕和背景粘连/选到整个场景，丢弃
                if bx <= 2 or by <= 2 or bx + bw_ >= W - 2 or by + bh_ >= H - 2:
                    continue
                ar = bw_ / float(bh_)
                if not (1.0 <= ar <= 4.5):
                    continue
                if a > best_area:
                    best, best_area = (int(bx), int(by), int(bw_), int(bh_)), a
            return best

        # Pass 0a/0b: 绝对亮阈值 + 腐蚀。腐蚀用来掐断卡片与背景之间的细亮桥
        for th in (190, 170):
            _, m = cv2.threshold(blur, th, 255, cv2.THRESH_BINARY)
            m = cv2.erode(m, erode_k, iterations=2)
            box = pick_rect(m, 0.012)
            if box is not None:
                return box

        # Pass 1: 亮白屏幕（前景=白）；面积下限低至 2.5%，识别板离得远时也能锁住
        _, bw_bright = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        box = pick_rect(bw_bright, 0.015)
        if box is not None:
            return box

        # Pass 2: 深色外框（前景=黑），内缩避开边框
        _, bw_dark = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        box = pick_rect(bw_dark, 0.06)
        if box is not None:
            x, y, w, h = box
            dx, dy = int(w * 0.12), int(h * 0.12)
            return (x + dx, y + dy, w - 2 * dx, h - 2 * dy)

        # Pass 3: 自适应阈值（2026-10-05）：逆光时白纸屏灰度(~123)低于全局阈值/Otsu(~154)，比地板(147)还暗，全局阈值必败；
        # 自适应阈值只看“比邻域亮”，屏幕(白像素 56%)与地板(3%)彻底分开；15x15 闭运算把黑字切开的纸条带粘回整块。
        bw_ad = cv2.adaptiveThreshold(blur, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY, 51, -12)
        bw_ad = cv2.morphologyEx(bw_ad, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (15, 15)))
        box = pick_rect(bw_ad, 0.012)
        if box is not None:
            return box

        rospy.loginfo_throttle(5.0, "[Board2] 未找到屏幕")
        return None

    def extract_digit_boxes(self, bw):
        """自适应筛选字符块：高度相对"行内最高块"归一（不再依赖固定比例，
        识别板远近都适用）。宽扁连排块丢弃；汉字块保留，交给模板匹配判别。"""
        n, labels, stats, _ = cv2.connectedComponentsWithStats(bw, 8)
        if n <= 1:
            return []
        hs = [stats[i, cv2.CC_STAT_HEIGHT] for i in range(1, n)
              if stats[i, cv2.CC_STAT_AREA] >= 10]
        if not hs:
            return []
        hmax = float(max(hs))
        boxes = []
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < 12:
                continue
            if h < hmax * 0.30 or h > hmax * 1.45:
                continue
            ar = w / float(h)
            if ar > 1.05:      # 宽扁条 = 多字粘连/边框残片
                continue
            boxes.append((int(x), int(y), int(w), int(h)))
        boxes.sort(key=lambda b: b[0])
        return boxes

    def read_number(self, boxes, gray):
        """逐块模板匹配，只收集匹配上数字的块并组合。
        返回 (number or None, [(x, ch, score), ...])，parts 仅含匹配成功的块。"""
        matches = []
        for (x, y, w, h) in boxes:
            crop = gray[y:y + h, x:x + w]
            ch, score = self.classify(crop)
            if ch is not None:
                matches.append((int(x), ch, round(score, 3)))
        if not matches:
            return None, []
        matches.sort(key=lambda t: t[0])
        chars = ''.join(p[1] for p in matches)
        try:
            num = int(chars)
        except ValueError:
            num = None
        if num is not None and 5 <= num <= 10:
            return num, matches
        # 组合无效（如混入误匹配块）时：采用分数最高的单字强匹配
        best = max(matches, key=lambda t: t[2])
        if best[2] >= 0.75 and best[1] in '56789':
            return int(best[1]), matches
        return None, matches

    def vote(self, result):
        """多帧防抖：最近 vote_frames 帧完全一致才返回结果"""
        self.recent.append(result)
        if len(self.recent) > self.vote_frames:
            self.recent.pop(0)
        if len(self.recent) < self.vote_frames:
            return None
        first = self.recent[0]
        if first is not None and all(r == first for r in self.recent):
            return first
        return None

    def announce(self, status, num):
        """发布结果（播报由主控 new.py 在停车后触发，这里不再 aplay）
        契约见主控文件头：{"ok":true,"state":"busy","n":7} / {"ok":true,"state":"idle","n":0}"""
        key = (status, num)
        now = time.time()
        payload = {"ok": True, "state": status, "n": int(num) if num else 0}
        if key == self.last_announce_key and now - self.last_announce_time < self.repub_interval:
            return
        self.publish_result(payload)
        self.last_announce_key = key
        self.last_announce_time = now
        if self.one_shot:
            # 一次触发只答一次：答完停掉识别省 CPU，等下一次开闸
            self.scanning = False

    def publish_result(self, payload):
        self.result_pub.publish(String(data=json.dumps(payload)))
        rospy.loginfo("[Board2] 识别结果: {}".format(payload))

    def no_answer(self, reason):
        """本轮到 deadline 仍无结论：明确回 ok=false 并自关闸。
        主控的决策表靠这条区分"识别失败"与"节点没起"，不用干等自己的超时。"""
        if not self.one_shot or not self.scanning:
            return
        if time.time() < self.deadline:
            return
        self.publish_result({"ok": False, "state": "unknown", "n": 0, "reason": reason})
        self.scanning = False
        rospy.logwarn("[Board2] 本轮无结论(%s)，已回 ok=false 并关闸", reason)

    # ================= 调试 =================
    def save_candidates(self, boxes, gray, line):
        """采集模式：保存疑似数字字符截图 + 整个第二行，供人工挑模板"""
        ts = int(time.time() * 1000)
        try:
            cv2.imwrite(os.path.join(self.save_dir, "line_{}.png".format(ts)), line)
            for idx, (x, y, w, h) in enumerate(boxes):
                crop = gray[y:y + h, x:x + w]
                if crop.size == 0:
                    continue
                cv2.imwrite(os.path.join(self.save_dir, "cand_{}_{}.png".format(ts, idx)), crop)
        except Exception as e:
            rospy.logwarn("[Board2] 保存候选失败: {}".format(e))

    def publish_debug(self, frame, box, parts, off_x, off_y, scale=1.0):
        """发布标注图到 board2/debug_image（rviz / rqt / viewer 里看）"""
        if not self.debug:
            return
        img = frame.copy()
        if box is not None:
            x, y, w, h = box
            cv2.rectangle(img, (x, y), (x + w, y + h), (255, 0, 0), 2)
            cv2.rectangle(img, (x, off_y), (x + w, y + h), (0, 255, 255), 2)
        inv = 1.0 / (scale or 1.0)   # parts 坐标在放大后的行图里，映射回原图
        for (px, ch, score) in (parts or []):
            cv2.putText(img, "{}:{:.2f}".format(ch, score),
                        (off_x + int(px * inv), off_y + 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        try:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(img, "bgr8"))
        except CvBridgeError:
            pass


if __name__ == '__main__':
    try:
        Board2Scanner()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
