#!/usr/bin/env python
# -*- coding: utf-8 -*-
# ─────────────────────────────────────────────────────────────────────────────
# new_all_11.py — 医疗送检机器人 · 单车主逻辑
#
# 干什么
#   扫码取任务 → 按 poses_dict 逐点跑一趟 → 到站/到窗播报 → 回扫码点取下一趟。
#   TEST_ROUNDS 用尽或队列空则按模式停车/重试。
#   每次到板二识别状态并记录实际结果的 MD5（见 §5b），Ctrl+C 自动写 Excel 到小车桌面（需 pip install openpyxl）。
#
# 启动顺序（顺序错会"车一动不动但程序不报错"）
#   1. roslaunch turn_on_wheeltec_robot navigation.launch   # 等 move_base 真起来
#   2. roslaunch usb_cam usb_cam-test.launch                # 板一/板二识别需要；只测导航可不起
#   3. rosrun turn_on_wheeltec_robot new_all_11.py          # 车上先 chmod +x 并删同名 .pyc
#
# 任务从哪来（USE_QR_SCAN 开关，定义在 §1）
#   True   真扫板一二维码：到扫码点开窗，识别结果经回调回填队列
#   False  读 TEST_ROUNDS 硬编码注入（现场没有板一显示屏时的调参兜底）
#
# 与识别节点的接口
#   板一：本文件发 <ns>/scan_state 触发 → 节点经 <ns>/erweima_shibie/result 回
#         ["A1","C4","GANRAO3"] 这类名字（GANRAO n = 第 n 框干扰样本，放弃其任务）。
#   板一和板二识别节点须使用 ns=car1 和相对话题名。
#   板二：发 <ns>/board2_state → 从 <ns>/board2/result 接收 idle/busy 及 n。
#
# ⚠ 扫码点 (0.35, 0.115, 0.0) 在本文件多处硬编码（28 条路线末点 + 若干 Point()），
#   改这个点必须全文件一起改。
# ─────────────────────────────────────────────────────────────────────────────


import rospy
import threading
import time
import json
import math
import random
import hashlib

from std_msgs.msg import String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Point, Quaternion, PoseWithCovarianceStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from actionlib_msgs.msg import GoalStatus
import actionlib
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from std_srvs.srv import Empty

import sumtwo_1b0


def task_priority(name):
    """ABC > BC > AC = AB；单点任务（测试模式）排在最后。"""
    return {"ABC": 3, "BC": 2, "AC": 1, "AB": 1}.get(name[:-1], 0)


# ─────────────────────────────────────────────────────────────────────────────
# §1 配置区 —— 现场要改的常量全在这一区
# ────────────────────   ─────────────────────────────────────────────────────────

# 单程调试：只执行 TEST_ROUNDS 中的一趟，不触发板一扫码。
USE_QR_SCAN = True

# 测试注入（仅 USE_QR_SCAN=False 时生效）。每个内层列表=一趟任务，跑完自动回扫码点注入下一趟。
# 合法任务名（28 个）：单站 A1~A4 / B1~B4 / C1~C4，双站 AB/BC/AC 1~4，三站 ABC1~4。
# 同一趟按 ABC > BC > AC = AB 排序；同级任务保持原顺序，单点任务最后。
TEST_ROUNDS = [
    ["AB3"],
]

# ── 开机盲走（new_all_6 起替代旧的"导航到扫码点"）──
# 摆车基准 = map 原点 (0,0,0)（amcl.launch 的 initial_pose），扫码区在正前方约 0.3m。
# 不发 move_base 目标：不依赖 AMCL/导航栈是否就绪，慢速直行的同时开扫码窗（识别与行进并行）。
BOOT_FWD_SPEED = 0.15   # 直行速度(m/s)。慢是为了压运动模糊
BOOT_FWD_SEC = 2.0      # 直行时长(s)。0.15×2.0=0.3m ≈ 原点到扫码点的距离
BOOT_SCAN_SEC = 6       # 开机扫码窗(s)。行进 2s + 刹停 0.5s 后仍留约 3.5s ≈ settle 1s + 2 批投票



# 空等自救：板一完整扫码窗为 15s，修正必须等整窗结果发布后再开始。
# 仍无任务，就再倒车重进一次（动作同第一次），最多这么多次；用满后回到原地无限重扫、不再移动。
MAX_IDLE_RETRIES = 5
# 修正之间的静置时长（Rate(2) 圈数，1 圈 0.5s）。留 18s 给板一
# 15s 完整扫描窗及结果回调，避免窗口尚未结束就倒车打断识别。
IDLE_RETRY_WAIT = 36  # 18s，长于板一完整扫码窗

# ── 识别板二调参 ──
# 板二点 (-1.00, 3.60, 3.14) 在各路线里的序号由 yin_dict2 给出。

# 位置容差。必须松于 TEB 的 xy_goal_tolerance，否则 TEB 停在容差带边缘时判据永不满足
# → 5s 脱困倒车 → 重发目标 → 无限循环。
BOARD2_XY_TOL = 0.15

# 车头容差。必须 >= TEB 的 yaw_goal_tolerance（阿克曼不能原地修车头，比 TEB 严就是死锁）。
BOARD2_YAW_TOL = 0.30

# yaw 落在 [WARN, TOL] 之间时打一条警告；识别成功率低先看它，别急着收紧 TOL。
BOARD2_YAW_WARN = 0.25

# 停稳确认时长：缩至 0.5s；仍要求位置和车头同时入框。
BOARD2_STOP_SEC = 0.5

# 等识别结果的上限（正常约 0.7s 收敛）；超时沿用原文件的 idle 兜底。
# 空闲点理论上最多停稳 0.5 + 等结果 2.0 秒，不含导航和播报启动开销。
BOARD2_TIMEOUT_SEC = 2.0

# 超时/识别失败时的处理："idle"=当空闲直接通过（仍会播 kongxian）；"busy"=原地等 N 秒。
BOARD2_ON_FAILURE = "idle"
BOARD2_BUSY_FALLBACK_N = 10

# 播报音频名（文件在 /home/wheeltec/wheeltec_robot/src/tts_make/audio/）。
BOARD2_AUDIO_IDLE = "kongxian"
BOARD2_AUDIO_BUSY_PREFIX = "manglv_"

# ── 板二精修 ──
# 第一脚停不进框是常态：TEB 一进 xy_goal_tolerance 圈就撒手，剩下那段是滑行，
# 而判据框和 TEB 的圈一样大（都 0.15），零余量。与其等 5s 硬截止再盲倒固定 0.3m，
# 不如停稳后按实测偏差就地修一次，修完直接重判——不重发目标，省掉 TEB 重新进场。

# 停稳超过它仍出框就动手；只精修一次，减少原地来回调整。
BOARD2_FIX_AFTER_SEC = 0.8

# 修正线速度。慢是为了 odom 计量准，也避免修过头
BOARD2_FIX_SPEED = 0.15

# 纵向偏差修到小于它就收手（留点余量，别贴着框边）
BOARD2_FIX_TARGET = 0.05

# 单次修正的距离与时间上限。时间上限 × 速度必须小于距离上限，
# 这样即使 odom 卡住不刷新，按时间盲走也走不出距离上限
BOARD2_FIX_MAX_DIST = 0.40
BOARD2_FIX_MAX_SEC = 2.5

# 最多修几次；用满仍出框就落回原来的脱困+重发兜底
BOARD2_FIX_MAX_TRIES = 1

# ── 板二进场限速 ──
# TEB 在离目标 xy_goal_tolerance 处就撒手，剩下那段是滑行；进圈速度
# = sqrt(2 * acc_lim_x * tol)，和腿长无关——所以在前面加路径点不会降速。
# 把最后一段的 max_vel_x 压下来，落点区间就被夹进判据框：cap=0.25 时，
# 真实减速度从 0.8 一路取到 0.15，落点都还在 ±0.15 框内。
# 通道 = dynamic_reconfigure 改 /move_base/TebLocalPlannerROS/max_vel_x。
# （TEB 源码 teb_local_planner_ros.cpp:163 把 reconfigure server 建在读参数的
#   同一个 NodeHandle 上，所以服务路径与参数路径同命名空间。）

# 总开关。关掉即等价 new_all_4
BOARD2_SLOWDOWN_ENABLE = True

# 距板二点多远开始限速(m)。必须大于"从进场速度降到 SLOWDOWN_VEL 所需距离"：
# 进场约 0.6m/s、真实减速约 0.35 → 需 0.42m，取 1.0m 留一倍余量。
# 各路线板二腿最短 1.45m，这条线一定越得过。
BOARD2_SLOWDOWN_DIST = 1.2

# 限速值(m/s)。再低更稳，但最后 1m 要 6.7s，不划算
BOARD2_SLOWDOWN_VEL = 0.25

# TEB 的 dynamic_reconfigure 节点。恢复值从这里读，不硬编码，跟着 yaml 走
BOARD2_TEB_NODE = "/move_base/TebLocalPlannerROS"

# 建通道时的等待上限(s)。注意 update_configuration 本身不接受 timeout 参数，
# 真调用时是阻塞到 move_base 应答为止——move_base 若卡死，整局本来也没了。
BOARD2_RECONFIG_TIMEOUT = 2.0

# ── MD5 任务记录（new_all_7 新增）──
# 每次完成板二识别，按实际状态“空闲”或“忙碌N”记录一条 MD5。
# 超时/失败时按 BOARD2_ON_FAILURE 的兜底状态记录。
MD5_EXCEL_PATH = "/home/wheeltec/Desktop/task_md5.xlsx"


class SingleRobotNavigator:

    # ─────────────────────────────────────────────────────────────────────────
    # §3 初始化：状态字段 → 三张表 → ROS 接线 → 连 move_base → 开机盲走开窗 → 取第一趟任务
    # ─────────────────────────────────────────────────────────────────────────

    def __init__(self):
        """单车导航器初始化，__main__ 调一次；返回后靠 rospy.spin() 撑着。"""

        # 单车模式初始化
        rospy.loginfo("Initializing Single-Robot Navigator...")
        namespace = rospy.get_namespace().strip("/")
        self.robot_name = rospy.get_param('~robot_name', namespace if namespace else "car1")
        rospy.loginfo("Navigator for %s started (Single Robot Mode)", self.robot_name)
        rospy.logwarn("[板一] 运行脚本: {}；USE_QR_SCAN={}；任务来源={}".format(
            __file__, USE_QR_SCAN, "板一识别" if USE_QR_SCAN else "TEST_ROUNDS 测试注入"))

        # 28 条路线。每条路线末 4 点是回程段：三个过渡点 (-1.00 / -0.50 / 0.00, 0.115) + 扫码点 (0.35, 0.115)。
        self.poses_dict = {
            "A1": [(0.64, 2.39, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.1, 3.5, 3.14), (-1.4, 3.5, 3.14), (-2.29, 2.43, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "A2": [(0.64, 2.37, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-1.5, 2.88, -1.57), (-1.59, 1.9, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "A3": [(0.64, 2.34, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-2.0, 1.87, -1.91), (-2.26, 1.28, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "A4": [(0.64, 2.34, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-1.55, 2.85, -1.57), (-1.62, 0.95, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "B1": [(1.19, 1.72, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.1, 3.5, 3.14), (-1.4, 3.5, 3.14), (-2.29, 2.43, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "B2": [(1.19, 1.73, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-1.5, 2.88, -1.57), (-1.59, 1.9, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "B3": [(1.19, 1.73, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-2.0, 1.87, -1.91), (-2.26, 1.28, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "B4": [(1.19, 1.72, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-1.55, 2.85, -1.57), (-1.62, 0.95, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "C1": [(1.19, 1.72, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.1, 3.5, 3.14), (-1.4, 3.5, 3.14), (-2.29, 2.43, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "C2": [(1.19, 1.73, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-1.5, 2.88, -1.57), (-1.59, 1.9, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "C3": [(1.19, 1.73, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-2.0, 1.87, -1.91), (-2.26, 1.28, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "C4": [(1.19, 1.72, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-1.55, 2.85, -1.57), (-1.62, 0.95, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "AB1": [(1.19, 1.72, 1.57), (0.99, 2.23, 2.31), (0.68, 2.37, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.1, 3.5, 3.14), (-1.4, 3.5, 3.14), (-2.34, 2.43, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "AB2": [(1.19, 1.72, 1.57), (0.99, 2.23, 2.31), (0.68, 2.37, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.2, 3.14), (-1.5, 2.88, -1.57), (-1.59, 1.9, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "AB3": [(1.19, 1.72, 1.57), (0.99, 2.23, 2.31), (0.68, 2.37, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-2.0, 1.87, -1.91), (-2.26, 1.28, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "AB4": [(1.19, 1.72, 1.57), (0.99, 2.23, 2.31), (0.68, 2.37, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.2, 3.14), (-1.55, 2.85, -1.57), (-1.62, 0.95, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "BC1": [(1.19, 1.68, 1.57), (1.34, 2.9, 1.57), (0.9, 3.6, 3.14), (-1.1, 3.5, 3.14), (-1.4, 3.5, 3.14), (-2.34, 2.43, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "BC2": [(1.19, 1.68, 1.57), (1.34, 2.9, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.2, 3.14), (-1.5, 2.88, -1.57), (-1.59, 1.9, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "BC3": [(1.19, 1.68, 1.57), (1.34, 2.9, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-2.0, 1.87, -1.91), (-2.28, 1.28, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "BC4": [(1.19, 1.68, 1.57), (1.34, 2.9, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.2, 3.14), (-1.55, 2.85, -1.57), (-1.62, 0.95, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "AC1": [(1.19, 1.72, 1.57), (0.99, 2.23, 2.31), (0.68, 2.38, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.1, 3.5, 3.14), (-1.4, 3.5, 3.14), (-2.34, 2.43, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "AC2": [(1.18, 1.73, 1.57), (0.99, 2.23, 2.31), (0.68, 2.38, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.2, 3.14), (-1.5, 2.88, -1.57), (-1.59, 1.9, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "AC3": [(1.19, 1.73, 1.57), (0.99, 2.23, 2.31), (0.68, 2.38, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-2.0, 1.87, -1.91), (-2.26, 1.28, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "AC4": [(1.19, 1.72, 1.57), (0.99, 2.23, 2.31), (0.68, 2.38, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.2, 3.14), (-1.55, 2.85, -1.57), (-1.62, 0.95, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "ABC1": [(1.19, 1.72, 1.57), (0.99, 2.23, 2.31), (0.68, 2.37, 2.5), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.1, 3.5, 3.14), (-1.1, 3.5, 3.14), (-2.34, 2.43, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "ABC2": [(1.19, 1.73, 1.57), (0.99, 2.23, 2.31), (0.68, 2.37, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.2, 3.14), (-1.5, 2.88, -1.57), (-1.59, 1.90, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "ABC3": [(1.19, 1.73, 1.57), (0.99, 2.23, 2.31), (0.68, 2.37, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.5, 3.14), (-2.00, 1.87, -1.91), (-2.29, 1.28, -1.57), (-1.0, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)],
            "ABC4": [(1.19, 1.72, 1.57), (0.99, 2.23, 2.31), (0.68, 2.37, 2.5), (1.05, 2.6, 1.57), (1.34, 2.95, 1.57), (0.9, 3.6, 3.14), (-1.5, 3.2, 3.14), (-1.55, 2.85, -1.57), (-1.62, 0.95, -1.57), (-1.2, 0.115, 0.0), (-0.5, 0.115, 0.0), (0.0, 0.115, 0.0), (0.35, 0.115, 0.0)]
        }
        # 语音点序号（1-based）：send_yin 的音频排位 = 序号在列表里的位置（第 1 个=取样句，第 2 个=送达句）。
        self.yin_dict = {
            "A1": [1, 7],
            "A2": [1, 7],
            "A3": [1, 7],
            "A4": [1, 7],
            "B1": [2, 6],
            "B2": [2, 6],
            "B3": [2, 6],
            "B4": [2, 6],
            "C1": [1, 6],
            "C2": [1, 6],
            "C3": [1, 6],
            "C4": [1, 6],
            "AB1": [1, 3, 9],
            "AB2": [1, 3, 9],
            "AB3": [1, 3, 9],
            "AB4": [1, 3, 9],
            "BC1": [1, 2, 6],
            "BC2": [1, 2, 6],
            "BC3": [1, 2, 6],
            "BC4": [1, 2, 6],
            "AC1": [1, 3, 9],
            "AC2": [1, 3, 9],
            "AC3": [1, 3, 9],
            "AC4": [1, 3, 9],
            "ABC1": [1, 3, 4, 8],
            "ABC2": [1, 3, 5, 9],
            "ABC3": [1, 3, 5, 9],
            "ABC4": [1, 3, 5, 9]
        }
        # 板二经过点在路线里的序号（1-based），进范围即播报空闲。
        self.yin_dict2 = {
            "A1": 5,
            "A2": 5,
            "A3": 5,
            "A4": 5,
            "B1": 4,
            "B2": 4,
            "B3": 4,
            "B4": 4,
            "C1": 4,
            "C2": 4,
            "C3": 4,
            "C4": 4,
            "AB1": 7,
            "AB2": 7,
            "AB3": 7,
            "AB4": 7,
            "BC1": 4,
            "BC2": 4,
            "BC3": 4,
            "BC4": 4,
            "AC1": 7,
            "AC2": 7,
            "AC3": 7,
            "AC4": 7,
            "ABC1": 6,
            "ABC2": 7,
            "ABC3": 7,
            "ABC4": 7
        }
        self.letter_counts = {'A':0, 'B':0, 'C':0}

        # 任务队列与运行状态
        self.tasks_lock = threading.Lock()
        self.task_queue = []
        self.qr_batch_active = False  # 本轮扫码结果已入队，完成后才接收下一轮
        # 板一判出的干扰样本框号(1~4)：回调只记账，播报在取任务处（见 assign_task_to_self）。
        self.interference_boxes = []
        self.current_task = None

        # MD5 记录：每次到板二只记一条“空闲” {"task","md5"}（见 §5b）。
        self.md5_records = []
        rospy.on_shutdown(self.save_md5_excel)

        self.task_start_time = time.time()
        self.scanning_in_progress = False
        rospy.loginfo("1.")
        self.TASK_LOW_THRESHOLD = rospy.get_param('~task_low_threshold', 2)
        self._just_finished_task_info = None
        rospy.loginfo("2.")
        # Robot State
        self.state_lock = threading.Lock()
        self.my_state = "IDLE"
        self.first_round = True  # 标记是否是第一圈
        self.test_round_idx = 0  # 测试模式: 已注入到 TEST_ROUNDS 的第几趟

        # 导航状态
        self.amcl_pose = None
        self.previous_pose_for_motion_check = None
        self.last_move_time = None
        self.last_position_check_time = None

        # ROS 发布与订阅（带命名空间）
        ns_prefix = "/" + self.robot_name + "/"
        rospy.loginfo("ROS话题前缀: {}".format(ns_prefix))

        self.state_pub = rospy.Publisher('/{}/state'.format(self.robot_name), String, queue_size=10)
        rospy.loginfo("3.")

        self.amcl_pose_sub = rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.amcl_pose_callback)
        self.qr_result_sub = (rospy.Subscriber(ns_prefix + "erweima_shibie/result", String,
                                               self.qr_task_callback) if USE_QR_SCAN else None)
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.scan_state_pub = (rospy.Publisher(ns_prefix + 'scan_state', String, queue_size=5)
                               if USE_QR_SCAN else None)

        # 识别板二：触发信号 + 结果回传
        self.board2_state_pub = rospy.Publisher(ns_prefix + 'board2_state', String, queue_size=5)
        self.board2_result_sub = rospy.Subscriber(ns_prefix + 'board2/result', String,
                                                  self.board2_result_callback)
        self.board2_result = None      # 最近一次识别结果(dict); None = 还没收到
        self.board2_lock = threading.Lock()
        self.board2_fix_tries = 0      # 本点已精修次数，每发一次板二目标清零

        # 板二进场限速：运行时改 TEB 的 max_vel_x，降速与恢复必须成对
        self.teb_reconfig = None           # 通道；None = 不可用，所有调用跳过
        self.teb_max_vel_default = None    # 恢复值，从参数服务器读，不硬编码
        self.board2_slowed = False         # 本轮是否已降速（一次性标志）

        # 里程计：用于脱困前复核车身是否真的停住。
        self.odom_pose = None
        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_callback)
        rospy.loginfo("4.")

        self.move_base_client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        # 连不上只报错不退出——但此后所有 send_goal 静默无效（车不动且不报错的头号原因）。
        server_connected = self.move_base_client.wait_for_server(rospy.Duration(10.0))
        if not server_connected:
            rospy.logerr("连接 /move_base 服务超时！请检查导航是否正常启动。")
        else:
            rospy.loginfo("Move_base action server connected.")
        rospy.loginfo("Move_base action server connected.")

        # 清除代价地图服务客户端
        self.clear_costmap_srv = rospy.ServiceProxy('/move_base/clear_costmaps', Empty)
        rospy.loginfo("5.")

        # TEB 限速通道。连不上就自动禁用，不影响其它任何功能
        if BOARD2_SLOWDOWN_ENABLE:
            self.init_teb_speedlimit()

        # 开机盲走（new_all_6）：不发坐标，慢速直行 BOOT_FWD_SEC 秒，行进途中开扫码窗。
        # 识别 settle/解码与行进并行，停稳时结果往往已经回来；不依赖 AMCL/导航栈是否就绪。
        if USE_QR_SCAN:
            self.lzj_thread(capture_duration=BOOT_SCAN_SEC)

        rospy.loginfo("[单车模式] 开机盲走: %.2fm/s x %.1fs" % (BOOT_FWD_SPEED, BOOT_FWD_SEC))
        boot_twist = Twist()
        boot_twist.linear.x = BOOT_FWD_SPEED
        boot_start = rospy.Time.now()
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and (rospy.Time.now() - boot_start).to_sec() < BOOT_FWD_SEC:
            self.cmd_vel_pub.publish(boot_twist)
            rate.sleep()

        # 停车
        self.cmd_vel_pub.publish(Twist())
        rospy.sleep(0.5)

        if USE_QR_SCAN:
            # 扫码窗已在行进中打开，结果由 qr_task_callback 回填队列；
            # 窗内没扫到也不要紧：assign 的空等循环会 3s 重扫 + 黄金位修正兜底
            self.assign_task_to_self()
        elif self.inject_test_round():   # 测试模式: 直接注入 TEST_ROUNDS 的第一趟
            self.assign_task_to_self()
        else:
            rospy.logerr("[测试] TEST_ROUNDS 为空或无有效任务, 启动后原地不动")
            self.finish_test_sequence()

        rospy.loginfo("6.")
        # 1Hz 心跳
        self.status_timer = rospy.Timer(rospy.Duration(1.0), self.publish_status)

        rospy.loginfo("Initialization complete. Single-Robot Navigator is running.")


    # ─────────────────────────────────────────────────────────────────────────
    # §4 ROS 回调 —— 只做"解析 + 存字段"，决策留给 §6/§7 的任务线程；
    #     回调里绝不做阻塞（sleep / 等结果 / block=True 播报），否则 spin 线程卡死、四个回调一起失联。
    # ─────────────────────────────────────────────────────────────────────────

    def amcl_pose_callback(self, msg):
        """存最新位姿。全文件的几何判据都吃它（AMCL 约 0.11m 阶梯）。"""
        self.amcl_pose = msg.pose.pose
        self.current_position_for_heartbeat = [self.amcl_pose.position.x, self.amcl_pose.position.y]

    def odom_callback(self, msg):
        """存最新里程计位姿，供停稳复核使用。"""
        self.odom_pose = msg.pose.pose

    def qr_task_callback(self, msg):
        """板一结果回调：整板识别后最多接收两个双点或三点任务。

        ⚠ GANRAO 不在这里播报：回调末尾要释放 is_udp_locked，发声一阻塞解锁就被推迟；
          真正播报在 assign_task_to_self（任务线程）。
        """
        if not USE_QR_SCAN:
            return
        data = msg.data.strip()
        if not data: return
        try:
            new_task_names = json.loads(data)
            rospy.loginfo("[板一] 本次识别结果: %s" % new_task_names)
            new_tasks_added = []
            with self.tasks_lock:
                batch_was_active = self.qr_batch_active
                candidates = []
                for name in new_task_names:
                    if not name:
                        continue

                    if name == "IDLE":
                        rospy.logwarn("[单车模式] 收到化验区 [空闲] 信号")
                        continue
                    elif name == "BUSY":
                        rospy.logwarn("[单车模式] 收到化验区 [忙碌] 信号")
                        continue
                    elif name.startswith("GANRAO"):
                        box = name[len("GANRAO"):]
                        if box.isdigit() and 1 <= int(box) <= 4 and box not in self.interference_boxes:
                            self.interference_boxes.append(box)
                        # py2 坑：中文 str % unicode 会触发隐式解码崩溃；在 unicode 域格式化再 encode。
                        rospy.logwarn((u"[板一] 判为干扰样本: 方框 %s，放弃该二维码的任务" % box).encode("utf-8"))
                        continue

                    # 单点任务跳过；双点 AB/AC/BC 和三点 ABC 都有对应路线。
                    if name not in self.poses_dict or len(name[:-1]) < 2:
                        rospy.loginfo("[板一] 跳过非双点/三点任务: {}".format(name))
                        continue

                    if not batch_was_active and name not in self.task_queue and name not in candidates:
                        candidates.append(name)

                candidates.sort(key=task_priority, reverse=True)
                for name in candidates[:2]:
                    self.task_queue.append(name)
                    new_tasks_added.append(name)
                    rospy.logwarn("[单车模式] 新增任务: {}".format(name))

                if new_tasks_added:
                    self.qr_batch_active = True

            if new_tasks_added:
                rospy.logwarn("[板一] 本轮选中任务: {}，当前队列: {}".format(
                    new_tasks_added, self.task_queue))
        except Exception as e:
            rospy.logerr("[单车模式] 二维码解析失败: {}".format(e))
        finally:
            self.scanning_in_progress = False
            self.is_udp_locked = False

    def board2_result_callback(self, msg):
        """板二结果回调：解析后暂存；怎么用由 run_board2_wait 决定。

        解析失败不抛异常，降级成 ok=false 走兜底。跑在 spin 线程，写结果必须持锁（本方法已持）。
        """
        try:
            data = json.loads(msg.data)
        except Exception as e:
            rospy.logerr("[板二] 结果 JSON 解析失败: {} | 原文: {}".format(e, msg.data))
            data = {"ok": False, "reason": "bad_json"}
        with self.board2_lock:
            self.board2_result = data
        rospy.loginfo("[板二] 收到识别结果: {}".format(data))

    def publish_status(self, event):
        """1Hz 心跳：把 robot / state / task_info / position 打包发到 /<robot>/state。"""
        status_msg = {"robot": self.robot_name, "state": self.my_state}
        if self.my_state == "BUSY" and self.current_task:
            status_msg["task_info"] = self.current_task
        if hasattr(self, 'current_position_for_heartbeat'):
            status_msg["position"] = self.current_position_for_heartbeat

        self.state_pub.publish(String(data=json.dumps(status_msg)))

        self._just_finished_task_info = None


    # ─────────────────────────────────────────────────────────────────────────
    # §5 任务来源（两条互斥路径）：真扫码 = lzj_thread 开窗等回调回填；
    #     测试注入 = inject_test_round 直接覆盖队列。走哪条由 USE_QR_SCAN 决定。
    # ─────────────────────────────────────────────────────────────────────────

    def lzj_thread(self, capture_duration=3, isthread=False, force_unlock=False,
                   clear_cache=True):
        """开一个"扫码接收窗口"：发 scan_state 触发信号，计时结束自动解锁。

        is_udp_locked 是窗口去重锁：窗口开着时再触发直接 return，所以窗口不会重叠。
        窗口是后台计时（isthread=False），不占停留时间。
        """

        if not USE_QR_SCAN:
            return

        if force_unlock:
            self.is_udp_locked = False
            self.scanning_in_progress = False
            rospy.logwarn("已强制释放视觉接收锁")
            return

        if getattr(self, 'is_udp_locked', False):
            return

        self.is_udp_locked = True
        self.scanning_in_progress = True
        rospy.loginfo("开启视觉接收窗口 ({}秒)".format(capture_duration))

        try:
            trigger_msg = json.dumps({"scanning_in_progress": True,
                                      "clear_cache": clear_cache})
            self.scan_state_pub.publish(String(data=trigger_msg))
            rospy.loginfo("已向 scan_state 发送触发与清空缓存信号")
        except Exception as e:
            rospy.logerr("发送触发信号失败: {}".format(e))

        def run_timer():
            try:
                rospy.sleep(capture_duration)
            finally:
                self.is_udp_locked = False
                self.scanning_in_progress = False
                rospy.loginfo("视觉接收窗口结束")

        if isthread:
            run_timer()
        else:
            t = threading.Thread(target=run_timer)
            t.setDaemon(True)
            t.start()

    def inject_test_round(self):
        """测试模式：把 TEST_ROUNDS 的下一趟覆盖进队列；没有更多趟返回 False。

        ⚠ 是整表覆盖不是追加；末尾强制 first_round=True 让本趟任务连跑（跑完一个直接下一个）。
        """
        if self.test_round_idx >= len(TEST_ROUNDS):
            return False

        tasks = list(TEST_ROUNDS[self.test_round_idx])
        self.test_round_idx += 1

        bad = [t for t in tasks if t not in self.poses_dict]
        if bad:
            rospy.logerr("[测试] 第 {} 趟里有任务名不在 poses_dict 中, 已跳过: {}".format(
                self.test_round_idx, bad))
        tasks = [t for t in tasks if t in self.poses_dict]
        if not tasks:
            rospy.logerr("[测试] 第 {} 趟没有有效任务, 尝试下一趟".format(self.test_round_idx))
            return self.inject_test_round()

        with self.tasks_lock:
            self.task_queue = tasks

        self.first_round = True

        rospy.logwarn("[测试] ===== 注入第 {}/{} 趟任务: {} =====".format(
            self.test_round_idx, len(TEST_ROUNDS), tasks))
        return True

    def finish_test_sequence(self):
        """测试模式全部跑完：取消目标 + 停车 + 置 IDLE，不再动。

        （目的：不进入空等循环的扫码重试与黄金位修正。）
        """
        self.move_base_client.cancel_all_goals()
        self.cmd_vel_pub.publish(Twist())
        with self.state_lock:
            self.my_state = "IDLE"
        rospy.logwarn("[测试] ===== TEST_ROUNDS 全部跑完, 已停车。Ctrl+C 结束节点 =====")


    # ─────────────────────────────────────────────────────────────────────────
    # §5b MD5 记录：板二空闲 → MD5 → Ctrl+C 落盘 Excel
    # ─────────────────────────────────────────────────────────────────────────

    def record_board2_md5(self, state, n=0):
        """按板二实际状态记录一条 MD5；忙碌时保留板面数字。"""
        value = u"忙碌{}".format(int(n)) if state == "busy" and n > 0 else u"空闲"
        md5_value = hashlib.md5(value.encode("utf-8")).hexdigest()
        self.md5_records.append({"task": value, "md5": md5_value})
        rospy.loginfo((u"[MD5] 板二 {} -> {} (第 {} 条)".format(
            value, md5_value, len(self.md5_records))).encode("utf-8"))

    def save_md5_excel(self):
        """Ctrl+C/节点退出时把 MD5 记录写成 Excel（单列，一行一个值）到小车桌面。

        ⚠ openpyxl 的 import 放在方法里：库没装只是存不了文件，不能让节点起不来。
        ⚠ on_shutdown 回调里只做文件 IO；任何异常都不许冒泡影响退出。
        """
        try:
            from openpyxl import Workbook
        except Exception as e:
            rospy.logerr("[MD5] 没装 openpyxl ({}), 保存失败, 共 {} 条: {}".format(
                e, len(self.md5_records),
                [(r["task"], r["md5"]) for r in self.md5_records]))
            return

        try:
            wb = Workbook()
            ws = wb.active
            ws.title = "md5"
            for record in self.md5_records:
                ws.append([record["md5"]])
            wb.save(MD5_EXCEL_PATH)
            rospy.loginfo("[MD5] 已保存 {} 条 MD5 到 {}".format(
                len(self.md5_records), MD5_EXCEL_PATH))
            for i, record in enumerate(self.md5_records, start=1):
                rospy.loginfo("[MD5] 第 {} 条: {} -> {}".format(i, record["task"], record["md5"]))
        except Exception as e:
            rospy.logerr("[MD5] 保存 Excel 失败: {}".format(e))


    # ─────────────────────────────────────────────────────────────────────────
    # §6 调度与执行：
    #     assign_task_to_self 等队列非空并起线程；execute_current_task 逐点跑完一个任务，
    #     收尾决定"连跑下一个 / 回扫码点取下一趟 / 失败剔除后怎么办"。
    # ─────────────────────────────────────────────────────────────────────────

    def assign_task_to_self(self):
        """等队列非空 → 按任务优先级取第一个 → 起后台线程执行。队列为空时循环重试扫码。

        空等机制：每 3 秒（Rate(2) × 6 圈）保留投票重触发；空等满 18s 执行第一次黄金位修正
        （盲倒 0.6m + 重进场），之后静置 IDLE_RETRY_WAIT 仍无任务才再修一次，最多 MAX_IDLE_RETRIES 次。
        修正前两处必查：队列是否已回填、盲倒途中是否回填——任一成立就取消修正直接取任务。
        """
        with self.tasks_lock:
            num_tasks = len(self.task_queue)

        if not USE_QR_SCAN and num_tasks == 0:
            if not self.inject_test_round():
                self.finish_test_sequence()
                return
            with self.tasks_lock:
                num_tasks = len(self.task_queue)

        rate = rospy.Rate(2)
        wait_count = 0
        idle_retry_count = 0

        # 等待任务队列非空
        while num_tasks == 0:
            if rospy.is_shutdown():
                return

            # 每 6 圈触发一次扫码（Rate(2) => 每圈 0.5s, 6 圈 = 3.0s）
            if wait_count % 6 == 0:
                rospy.logwarn("[单车模式] 任务队列为空，触发扫码获取新任务...")
                self.lzj_thread(capture_duration=3, isthread=False,
                                clear_cache=False)

            rate.sleep()
            wait_count += 1

            # 每圈先复查队列：识别结果随时可能回填，回填了立刻去取任务。
            # 放在修正判据之前是必须的——10-14 日志里"执行黄金位修正"比"新增任务"
            # 早 0.1~0.2s，等于刚扫出来就白倒一趟。
            with self.tasks_lock:
                num_tasks = len(self.task_queue)
            if num_tasks > 0:
                break

            # 每次至少等满 18s，让板一 15s 窗口完成并发布后才考虑修正。
            trigger_at = IDLE_RETRY_WAIT
            if wait_count == trigger_at and idle_retry_count < MAX_IDLE_RETRIES:
                with self.tasks_lock:
                    current_tasks = len(self.task_queue)

                if current_tasks == 0:
                    idle_retry_count += 1
                    rospy.logwarn("[单车模式] 长时间无任务，执行黄金位修正（第 {}/{} 次）".format(
                        idle_retry_count, MAX_IDLE_RETRIES))

                    # ⚠ 这里绝不能提前关视觉闸门。闸门一关，正在飞的那批解码结果会在
                    # callback 的 `not scanning_in_progress` 检查处被丢掉，下面"倒车途中
                    # 回填就取消修正"也就永远等不到回填、成了死代码。
                    # 10-14 10:24:42 实测：BC1/ABC2 已连投 2 批正要发布，闸门早 0.2s 被关，
                    # 结果整轮作废，车白倒一趟。
                    # 盲倒 0.6m（-0.3 m/s × 2s）；期间队列一回填立刻停手，取消本次修正
                    rospy.logwarn("[单车模式] 执行强制后退...")
                    twist = Twist()
                    twist.linear.x = -0.3
                    twist.angular.z = 0.0
                    start_back = rospy.Time.now()
                    aborted = False
                    while (rospy.Time.now() - start_back).to_sec() < 2 and not rospy.is_shutdown():
                        with self.tasks_lock:
                            if self.task_queue:
                                aborted = True
                                break
                        self.cmd_vel_pub.publish(twist)
                        rospy.sleep(0.1)

                    self.cmd_vel_pub.publish(Twist())

                    if aborted:
                        with self.tasks_lock:
                            num_tasks = len(self.task_queue)
                        rospy.logwarn("[单车模式] 后退中识别出任务，取消黄金位修正，直接走")
                        break

                    rospy.sleep(0.5)

                    # 重进场到扫码点（15s 封顶）
                    rospy.logwarn("[单车模式] 导航到黄金修正点 (0.35, 0.115, 0.0)")
                    corrected_goal = MoveBaseGoal()
                    corrected_goal.target_pose.header.frame_id = "map"
                    corrected_goal.target_pose.header.stamp = rospy.Time.now()
                    corrected_goal.target_pose.pose.position = Point(0.35, 0.115, 0.0)
                    cq = quaternion_from_euler(0, 0, 0.0)
                    corrected_goal.target_pose.pose.orientation = Quaternion(cq[0], cq[1], cq[2], cq[3])

                    self.move_base_client.send_goal_and_wait(corrected_goal, rospy.Duration(15.0))
                    rospy.logwarn("[单车模式] 黄金位修正完成，重新扫码...")

                    wait_count = 0

            with self.tasks_lock:
                num_tasks = len(self.task_queue)

        # 取任务执行：ABC > BC > AC = AB；Python 排序稳定，同级保持入队顺序。
        with self.tasks_lock:
            self.task_queue.sort(key=task_priority, reverse=True)
            rospy.logwarn("[单车模式] 当前任务列表: {}".format(self.task_queue))
            task_info = self.task_queue[0]

        # 板一干扰样本播报：block=True 精确等音频放完（2.88~3.00s），播完清空防重复念。
        # 放在任务线程而不是回调里，3 秒阻塞不影响扫码窗锁。
        with self.tasks_lock:
            boxes = list(self.interference_boxes)
            self.interference_boxes = []
        for box in boxes:
            rospy.logwarn((u"[板一] 播报干扰样本: 方框 %s（该二维码任务已放弃）" % box).encode("utf-8"))
            sumtwo_1b0.play_audio(str("ganrao_%s" % box), block=True)

        self.current_task = task_info
        self.my_state = "BUSY"

        rospy.loginfo("[单车模式] 开始执行任务: {}".format(self.current_task))

        self.task_start_time = time.time()
        exec_thread = threading.Thread(target=self.execute_current_task)
        exec_thread.setDaemon(True)
        exec_thread.start()

    def execute_current_task(self):
        """逐点导航一个任务：每点发目标 → 等判据放行 → 收尾出队并决定下一步去哪。

        ⚠ 任何异常 → 任务判失败并从队列剔除（一趟损失 8~18 分），所以宁可放行也别抛异常；
          点位处理异常也会导致该任务失败。
        ⚠ 序号口径：enumerate(waypoints, start=1)，yin_dict / yin_dict2 全是 1-based。
        """
        task_info = self.current_task
        if not task_info:
            rospy.logwarn("[单车模式] 无任务可执行")
            with self.state_lock:
                self.my_state = "IDLE"
            return

        success = True
        rospy.loginfo("[单车模式] 开始执行任务: {}".format(task_info))

        # 上一趟若被 Ctrl+C 或异常打断，限速可能还留在低值；每趟开头无条件还一次
        self.restore_teb_speed("任务开始")

        try:
            waypoints = self.poses_dict.get(task_info)
            yinparts = self.yin_dict.get(task_info, [])
            # 板二识别停靠点序号。
            board2_index = self.yin_dict2.get(task_info)
            if not waypoints:
                rospy.logerr("[单车模式] 未找到任务 '{}' 的路径点".format(task_info))
                raise ValueError("Waypoints for '{}' not in poses_dict".format(task_info))

            self.previous_pose_for_motion_check = self.amcl_pose
            self.last_move_time = rospy.Time.now()
            self.last_position_check_time = None

            rate = rospy.Rate(5)

            for idx, (goal_x, goal_y, goal_yaw) in enumerate(waypoints, start=1):
                if rospy.is_shutdown():
                    rospy.logwarn("[单车模式] 节点退出，任务 {} 未完成".format(task_info))
                    return
                self.last_move_time = rospy.Time.now()

                goal = MoveBaseGoal()
                goal.target_pose.header.frame_id = "map"
                goal.target_pose.header.stamp = rospy.Time.now()
                goal.target_pose.pose.position = Point(goal_x, goal_y, 0.0)

                q = quaternion_from_euler(0, 0, goal_yaw)
                goal.target_pose.pose.orientation = Quaternion(q[0], q[1], q[2], q[3])
                rospy.loginfo("[单车模式] 任务 '{}' 发送目标点 {}: x={:.2f}, y={:.2f}, yaw={:.2f}".format(
                    task_info, idx, goal_x, goal_y, goal_yaw))

                self.move_base_client.send_goal(goal)

                if board2_index is not None and idx == board2_index:
                    self.board2_fix_tries = 0
                    rospy.loginfo("[板二] 目标点 {} 是识别板二停靠点, 将停稳 {}s 后触发识别".format(
                        idx, BOARD2_STOP_SEC))

                while not rospy.is_shutdown():
                    back_recovery, goal_completed, audio_sent = self.check_goal_completion_detailed(
                        goal.target_pose.pose, idx, yinparts, task_info, self.last_move_time, goal,
                        board2_index
                    )

                    if goal_completed:
                        current_state = self.move_base_client.get_state()
                        if current_state in [GoalStatus.ACTIVE, GoalStatus.PENDING]:
                            self.move_base_client.cancel_goal()
                        audio_str = "(audio sent)" if audio_sent else ""
                        rospy.loginfo("[单车模式] 目标点 {} 完成 {}".format(idx, audio_str))
                        break

                    rate.sleep()

                if rospy.is_shutdown():
                    rospy.logwarn("[单车模式] 节点退出，任务 {} 未完成".format(task_info))
                    return

            rospy.loginfo("[单车模式] 任务 {} 完成!".format(task_info))

            # 删除已完成的任务
            with self.tasks_lock:
                if self.task_queue and self.task_queue[0] == task_info:
                    self.task_queue.pop(0)
                    rospy.loginfo("[单车模式] 已移除完成任务，剩余队列: {}".format(self.task_queue))

            # 检查队列是否还有任务
            with self.tasks_lock:
                has_remaining_tasks = len(self.task_queue) > 0

            if has_remaining_tasks:
                # 队列仍有任务时继续执行（测试注入模式可能一次有多个）
                rospy.loginfo("[单车模式] 本轮还有任务，继续执行下一个")
                self.assign_task_to_self()
            else:
                # 本趟任务全部完成：真扫码模式返场取下一趟；测试模式直接注入下一趟。
                self.first_round = False
                if USE_QR_SCAN:
                    rospy.loginfo("[单车模式] 本趟任务完成, 导航到扫码点")
                    self.execute_forward_to_moveside()
                    # 真扫码: 回扫码点开 10s 窗扫板一, 等结果回填队列
                    with self.tasks_lock:
                        self.qr_batch_active = False
                    self.lzj_thread(capture_duration=10)
                    self.assign_task_to_self()
                elif self.inject_test_round():   # 测试模式: 注入 TEST_ROUNDS 的下一趟
                    self.assign_task_to_self()
                else:
                    self.finish_test_sequence()

        except rospy.ROSInterruptException:
            return
        except Exception as e:
            rospy.logerr("[单车模式] 任务执行失败: {}".format(e))
            success = False

        if not success:
            rospy.logwarn("[单车模式] 任务 '{}' 执行失败".format(task_info))
            with self.tasks_lock:
                if self.task_queue and self.task_queue[0] == task_info:
                    del self.task_queue[0]
                    rospy.logwarn("[单车模式] 已剔除失败任务 '{}'".format(task_info))
            with self.state_lock:
                self.my_state = "IDLE"
            rospy.sleep(2.0)
            if USE_QR_SCAN:
                # 真扫码: 失败任务已剔除, 直接回等队列。
                # 队列空了会进空等循环（3s 重扫、7.5s 黄金位修正一次），这是比赛行为。
                with self.tasks_lock:
                    if not self.task_queue:
                        self.qr_batch_active = False
                self.assign_task_to_self()
            else:
                # 测试模式: 不能直接进空等循环——空了会让车自己倒车重导航；
                # 分流为继续下一趟或收尾停车。
                with self.tasks_lock:
                    still_has_tasks = len(self.task_queue) > 0
                if still_has_tasks:
                    self.assign_task_to_self()
                elif self.inject_test_round():
                    self.assign_task_to_self()
                else:
                    self.finish_test_sequence()


    # ─────────────────────────────────────────────────────────────────────────
    def check_goal_completion_detailed(self, goal_pose, waypoint_index, yinparts, current_task, last_move_time, goal,
                                       board2_index=None):
        """返回 (back_recovery, goal_completed, audio_sent)。"""
        time_since_last_move = (rospy.Time.now() - last_move_time).to_sec()
        if time_since_last_move > 3.5 and self.current_task:
            if self.is_really_stopped():
                rospy.logwarn("[{}] Goal {} timeout after 5s, forcing skip".format(self.robot_name, waypoint_index))
                self.execute_recovery_behavior(goal, -0.2, 1.5)
                return True, False, False

        # 板二点：第三档严格判据（命中即 return）
        if board2_index is not None and waypoint_index == board2_index:
            return self.handle_board2_point(goal_pose, goal)

        is_audio_waypoint = waypoint_index in yinparts
        if is_audio_waypoint:
            # 每帧测速（副作用：刷新停稳秒表）
            is_moving = self.check_robot_motion()

            # 入框 0.10m（⚠ 比 TEB 的 0.12 还严，这把锁几乎走不到，实际靠下面的 move_base_done 兜底）
            in_box = self.is_goal_reached(goal_pose, 0.22, 0.3, 3)

            move_base_done = (self.move_base_client.get_state() == GoalStatus.SUCCEEDED)

            stopped_duration = (rospy.Time.now() - self.last_move_time).to_sec()

            # 双重锁：move_base 宣布到达，或（入框 且 停稳超过 1.5s）
            if move_base_done or (in_box and stopped_duration > 1.5):
                rospy.loginfo("[%s] 车身已入框并停稳，触发播报" % self.robot_name)

                self.move_base_client.cancel_goal()

                # 刹车 0.5s
                brake_start = rospy.Time.now()
                real_stop_needed = ('C' in current_task and waypoint_index == 1) or (current_task[-1] in ('2', '4') and yinparts and waypoint_index == yinparts[-1])
                while not rospy.is_shutdown():
                    held = (rospy.Time.now() - brake_start).to_sec()
                    if real_stop_needed:
                        if held > 1.0 and self.is_really_stopped():
                            break
                        if held > 3.0:
                            break
                    elif held >= 0.5:
                        break
                    self.cmd_vel_pub.publish(Twist())
                    rospy.sleep(0.05)

                rospy.loginfo("[%s] 启动语音播报" % self.robot_name)
                self.send_audio_for_waypoint(current_task, yinparts, waypoint_index)
                return False, True, True
        else:
            # 普通点：松框进框 →（精框 或 发出满 3s）放行。
            # ⚠ robot_idle_long_enough 名字骗人：普通点不调 check_robot_motion，秒表停在"发目标时刻"，
            #   所以它是"目标发出满 3s"的墙钟，车还在滚也会放行——求节奏不求停准。
            loose_goal_reached = self.is_goal_reached(goal_pose, 0.7, 0.7, 1.57)

            if loose_goal_reached:
                precise_goal_reached = self.is_goal_reached(goal_pose, 0.25, 0.2, 0.2)
                robot_idle_long_enough = time_since_last_move > 3.0

                if robot_idle_long_enough or precise_goal_reached:
                    rospy.loginfo("[{}] Regular waypoint {} reached".format(self.robot_name, waypoint_index))
                    return False, True, False

        return False, False, False

    def handle_board2_point(self, goal_pose, goal):
        """板二点第三档判据：位置 + yaw + 停稳 三项全要，命中后阻塞式跑完识别流程。

        ⚠ 第一行必须调 check_robot_motion() 起秒表，否则"停稳时长"其实是"发目标至今"。
        ⚠ 不接受 move_base SUCCEEDED 单独放行（它不保证停住），也没有普通点那条 3s 逃生门。
        出框且真停稳时先就地精修，修完回主循环重判——不重发目标，省掉 TEB 重新进场那段。
        """
        self.check_robot_motion()
        self.apply_board2_slowdown(goal_pose)

        stopped_duration = (rospy.Time.now() - self.last_move_time).to_sec()
        in_box = self.is_goal_reached(goal_pose, BOARD2_XY_TOL, BOARD2_XY_TOL, BOARD2_YAW_TOL)

        if not in_box:
            # 停稳够久还出框：按实测偏差修一次，比等 5s 硬截止再盲倒 0.3m 划算
            if stopped_duration > BOARD2_FIX_AFTER_SEC and self.board2_fix_tries < BOARD2_FIX_MAX_TRIES:
                if self.is_really_stopped():
                    self.board2_fix_tries += 1
                    try:
                        self.fix_board2_position(goal_pose)
                    except Exception as e:
                        # 同 run_board2_wait：异常不许冒泡，冒上去整个任务判失败出队
                        rospy.logerr("[板二] 精修异常, 交给 5s 兜底: {}".format(e))
            return False, False, False

        if stopped_duration <= BOARD2_STOP_SEC:
            return False, False, False

        # odom 复核真停稳：AMCL 位移秒表看不出 <5cm/s 的爬行，还在晃就开闸会把
        # 运动模糊帧喂给视觉（板二识别不到的主因之一）。没真停住就等下一轮重判。
        if not self.is_really_stopped():
            return False, False, False

        # yaw 落在警告带里就报一条（识别分数低了先看它，别收紧 TOL）
        if not self.is_goal_reached(goal_pose, BOARD2_XY_TOL, BOARD2_XY_TOL, BOARD2_YAW_WARN):
            rospy.logwarn("[板二] 车头偏差在 {}~{} rad 之间, 识别分数可能偏低".format(
                BOARD2_YAW_WARN, BOARD2_YAW_TOL))

        # 先松手：不 cancel 的话 TEB 还在追目标，会跟后面发的零速打架
        self.move_base_client.cancel_goal()
        rospy.loginfo("[板二] 已停稳 {:.2f}s, 触发识别".format(stopped_duration))

        try:
            self.run_board2_wait()
        except Exception as e:
            # 异常不许冒泡：冒上去整个任务判失败出队（一趟损失 8~18 分），板二最坏只是没停成。
            rospy.logerr("[板二] 识别流程异常, 直接放行: {}".format(e))
        finally:
            # 限速必须还回去，否则后面每条腿都按 0.25 爬
            self.restore_teb_speed("板二点完成")
        return False, True, False

    def run_board2_wait(self):
        """板二识别流程：清旧结果 → 发触发 → 轮询等结果（全程零速按住车）→ 播报 → 忙碌原地等 n 秒。

        ⚠ 整段阻塞不返回：等待期间没人调 check_robot_motion，秒表会冻结；
           识别上限控制在 2s，空闲结果一收到便立即放行。
        ⚠ 播报一律 block=False：idle 要"播报与起步同时发生"；busy 时音频 2.3s 在等待期内放完。
        ⚠ 顺序"先播再等"，否则话没说完车就动。
        """

        t_start = rospy.Time.now()

        # 先清旧结果，否则会在触发同一帧读到上次的过期数据直接放行
        with self.board2_lock:
            self.board2_result = None

        # 发触发（识别节点若是"常开式"也无害）
        self.board2_state_pub.publish(String(data=json.dumps({"scanning_in_progress": True})))
        rospy.loginfo("[板二] 已发送触发, 最多等 {}s".format(BOARD2_TIMEOUT_SEC))

        result = None
        deadline = t_start + rospy.Duration(BOARD2_TIMEOUT_SEC)
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            self.cmd_vel_pub.publish(Twist())
            with self.board2_lock:
                result = self.board2_result
            if result is not None:
                break
            rate.sleep()

        # ---------------- 决策：三种结局 ----------------
        if result is None:
            rospy.logerr("[板二] {}s 内没收到任何结果(识别节点没起 / 相机没图 / 话题名不对), 按 {} 处理".format(
                BOARD2_TIMEOUT_SEC, BOARD2_ON_FAILURE))
            state = BOARD2_ON_FAILURE
            n = BOARD2_BUSY_FALLBACK_N if BOARD2_ON_FAILURE == "busy" else 0
        elif not result.get("ok"):
            rospy.logerr("[板二] 识别失败(reason={}), 按 {} 处理".format(
                result.get("reason"), BOARD2_ON_FAILURE))
            state = BOARD2_ON_FAILURE
            n = BOARD2_BUSY_FALLBACK_N if BOARD2_ON_FAILURE == "busy" else 0
        else:
            state = result.get("state", "idle")
            n = result.get("n", 0) if state == "busy" else 0

        self.record_board2_md5(state, n)

        # ---------------- 播报（一律后台播）----------------
        if state == "busy" and n > 0:
            audio_name = "{}{}".format(BOARD2_AUDIO_BUSY_PREFIX, int(n))
        else:
            # idle / 超时 / ok=false 一律播空闲句
            audio_name = BOARD2_AUDIO_IDLE
        sumtwo_1b0.play_audio(audio_name, block=False)

        # ---------------- 忙碌则原地等待（先播再等，音频在等待期内放完）----------------
        if n > 0:
            dwell = n   # 按板面数字停留；不再用 BOARD2_DWELL_OVERRIDE 固定值
            rospy.loginfo("[板二] 化验区忙碌, 按板面停留 %ds" % n)
            dwell_end = rospy.Time.now() + rospy.Duration(dwell)
            rate_wait = rospy.Rate(10)
            while not rospy.is_shutdown() and rospy.Time.now() < dwell_end:
                self.cmd_vel_pub.publish(Twist())
                rate_wait.sleep()

        rospy.loginfo("[板二] 完成: state={} n={} 板二点总耗时 {:.2f}s".format(
            state, n, (rospy.Time.now() - t_start).to_sec()))

    def init_teb_speedlimit(self):
        """建立 TEB 动态改参通道，并把 yaml 里的 max_vel_x 读成恢复值。

        任何一步失败就把通道置 None，后续调用全部跳过——限速是优化，
        不能让它变成任务失败的原因（所以 import 也放在 try 里：模块缺失时
        只是丢掉这个优化，而不是整个节点起不来）。
        """
        self.teb_reconfig = None
        try:
            self.teb_max_vel_default = rospy.get_param(BOARD2_TEB_NODE + "/max_vel_x")
        except Exception as e:
            rospy.logwarn("[限速] 读不到 {}/max_vel_x ({}), 限速功能关闭".format(
                BOARD2_TEB_NODE, e))
            return

        try:
            import dynamic_reconfigure.client
            self.teb_reconfig = dynamic_reconfigure.client.Client(
                BOARD2_TEB_NODE, timeout=BOARD2_RECONFIG_TIMEOUT)
            rospy.loginfo("[限速] TEB 通道就绪, max_vel_x 恢复值={:.2f}".format(
                self.teb_max_vel_default))
        except Exception as e:
            self.teb_reconfig = None
            rospy.logwarn("[限速] 连不上 {} ({}), 限速功能关闭".format(BOARD2_TEB_NODE, e))

    def set_teb_max_vel(self, value, why):
        """改 TEB 的 max_vel_x，把回读值打进日志。失败只 warn 不抛。

        update_configuration 只收 changes 一个参数（没有 timeout），
        回读值来自它的返回，用来当场确认改动真的生效了。
        """
        if self.teb_reconfig is None:
            return False
        try:
            cfg = self.teb_reconfig.update_configuration({"max_vel_x": value})
            rospy.loginfo("[限速] max_vel_x -> {:.2f} (回读 {:.2f}, {})".format(
                value, cfg.get("max_vel_x", -1.0), why))
            return True
        except Exception as e:
            rospy.logwarn("[限速] 改 max_vel_x 失败 ({}), 本轮放弃限速".format(e))
            return False

    def restore_teb_speed(self, why):
        """把 max_vel_x 还回 yaml 值。幂等：没降过速就直接返回。"""
        if not self.board2_slowed:
            return
        self.board2_slowed = False
        if self.teb_max_vel_default is not None:
            self.set_teb_max_vel(self.teb_max_vel_default, why)

    def apply_board2_slowdown(self, goal_pose):
        """板二腿上的虚拟降速线：距目标进入 BOARD2_SLOWDOWN_DIST 就压低 TEB 限速。

        只允许在"当前目标就是板二点"时调用——普通点分支不调 check_robot_motion，
        那里的硬截止量的是"发目标至今"，给它降速会误判死。
        一次性：降过就置标志，后面每帧直接返回，不重复调服务。
        """
        if self.board2_slowed or self.teb_reconfig is None or self.amcl_pose is None:
            return
        dist = math.hypot(goal_pose.position.x - self.amcl_pose.position.x,
                          goal_pose.position.y - self.amcl_pose.position.y)
        if dist > BOARD2_SLOWDOWN_DIST:
            return
        if self.set_teb_max_vel(BOARD2_SLOWDOWN_VEL, "距板二点 {:.2f}m".format(dist)):
            self.board2_slowed = True

    def is_really_stopped(self, watch_sec=0.3, tol=0.02):
        """用 odom 复核"真停住了"：AMCL 每 0.11m 才校正一次，慢于 5cm/s 的爬行它看不出来。

        板二点慢速对位时会被误判成停稳，这里挡一下，免得把还在挪的车倒走。
        """
        if self.odom_pose is None:
            return True

        start = self.odom_pose
        rospy.sleep(watch_sec)
        if self.odom_pose is None:
            return True

        moved = math.hypot(self.odom_pose.position.x - start.position.x,
                           self.odom_pose.position.y - start.position.y)
        return moved <= tol

    def goal_error(self, goal_pose):
        """目标相对当前 AMCL 位姿的偏差 (dx, dy, yaw_diff)，map 坐标系。

        与 is_goal_reached 同一套算法，只是把分量交出来给精修用（那边只回 True/False）。
        amcl_pose 为空时返回三个 None。
        """
        if self.amcl_pose is None:
            return None, None, None

        dx = goal_pose.position.x - self.amcl_pose.position.x
        dy = goal_pose.position.y - self.amcl_pose.position.y

        _, _, robot_yaw = euler_from_quaternion(
            [self.amcl_pose.orientation.x, self.amcl_pose.orientation.y, self.amcl_pose.orientation.z,
             self.amcl_pose.orientation.w])
        _, _, goal_yaw = euler_from_quaternion(
            [goal_pose.orientation.x, goal_pose.orientation.y, goal_pose.orientation.z,
             goal_pose.orientation.w])
        yaw_diff = (goal_yaw - robot_yaw + math.pi) % (2 * math.pi) - math.pi

        return dx, dy, yaw_diff

    def fix_board2_position(self, goal_pose):
        """就地精修：按实测纵向偏差直线走回框内，全程不重发导航目标。

        偏差从 AMCL 读（知道差多少），位移用 odom 量（走得准不准）。
        只修纵向：板二点在走廊直道上，横向本来就在框内，转头修反而更慢。
        """
        dx, dy, yaw_diff = self.goal_error(goal_pose)
        if dx is None:
            rospy.logwarn("[板二] 无定位数据, 跳过精修")
            return

        _, _, robot_yaw = euler_from_quaternion(
            [self.amcl_pose.orientation.x, self.amcl_pose.orientation.y, self.amcl_pose.orientation.z,
             self.amcl_pose.orientation.w])

        # 投影到车头方向：正=目标在前方要前进，负=目标在后方要倒车
        forward_err = dx * math.cos(robot_yaw) + dy * math.sin(robot_yaw)
        distance = min(abs(forward_err) - BOARD2_FIX_TARGET, BOARD2_FIX_MAX_DIST)
        if distance <= 0:
            return

        direction = 1.0 if forward_err > 0 else -1.0
        rospy.logwarn("[板二] 停稳仍出框 dx={:+.3f} dy={:+.3f} dyaw={:+.3f}, 第 {}/{} 次精修: {} {:.2f}m".format(
            dx, dy, yaw_diff, self.board2_fix_tries, BOARD2_FIX_MAX_TRIES,
            "前进" if direction > 0 else "后退", distance))

        # 松手，否则 TEB 还在追目标会和这里的指令打架
        self.move_base_client.cancel_goal()

        twist = Twist()
        twist.linear.x = direction * BOARD2_FIX_SPEED
        start_odom = self.odom_pose
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        travelled = 0.0

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed > BOARD2_FIX_MAX_SEC:
                break

            if start_odom is not None and self.odom_pose is not None:
                travelled = math.hypot(self.odom_pose.position.x - start_odom.position.x,
                                       self.odom_pose.position.y - start_odom.position.y)
            else:
                travelled = elapsed * BOARD2_FIX_SPEED

            if travelled >= distance:
                break

            self.cmd_vel_pub.publish(twist)
            rate.sleep()

        self.cmd_vel_pub.publish(Twist())
        rospy.sleep(0.3)

        # 秒表归零：修完要重新计"停稳 1.0s"，5s 硬截止也从此刻起算
        self.previous_pose_for_motion_check = self.amcl_pose
        self.last_position_check_time = None
        self.last_move_time = rospy.Time.now()
        rospy.loginfo("[板二] 精修完成, 实际走了 {:.2f}m".format(travelled))

    def is_goal_reached(self, goal_pose, x_tol, y_tol, yaw_tol):
        """矩形框 + yaw 差的到位判断，全文件唯一的几何比较入口（容差由调用方传）。

        ⚠ 数据源是 AMCL（约 0.11m 阶梯），不是 TF；yaw 差已归一化到 [-pi, pi]。
        """
        if self.amcl_pose is None: return False

        dx = goal_pose.position.x - self.amcl_pose.position.x
        dy = goal_pose.position.y - self.amcl_pose.position.y

        _, _, robot_yaw = euler_from_quaternion(
            [self.amcl_pose.orientation.x, self.amcl_pose.orientation.y, self.amcl_pose.orientation.z,
             self.amcl_pose.orientation.w])
        _, _, goal_yaw = euler_from_quaternion(
            [goal_pose.orientation.x, goal_pose.orientation.y, goal_pose.orientation.z,
             goal_pose.orientation.w])
        yaw_diff = (goal_yaw - robot_yaw + math.pi) % (2 * math.pi) - math.pi

        return abs(dx) <= x_tol and abs(dy) <= y_tol and abs(yaw_diff) <= yaw_tol

    def check_robot_motion(self):
        """测速并维护"最后移动时刻"秒表：位移 >1cm 就刷新 last_move_time。

        ⚠ 任何想要"停稳"语义的分支必须先自己调本方法起表，不能复用 last_move_time
           （普通点不调它，那里的秒表就是"发目标时长"）。
        """
        current_time = rospy.Time.now()
        if self.last_position_check_time and (current_time - self.last_position_check_time).to_sec() < 0.2:
            return False
        self.last_position_check_time = current_time

        if self.amcl_pose is None or self.previous_pose_for_motion_check is None:
            self.previous_pose_for_motion_check = self.amcl_pose
            return False

        dx = self.amcl_pose.position.x - self.previous_pose_for_motion_check.position.x
        dy = self.amcl_pose.position.y - self.previous_pose_for_motion_check.position.y
        self.previous_pose_for_motion_check = self.amcl_pose

        if math.hypot(dx, dy) > 0.01:
            self.last_move_time = current_time
            return True
        return False

    def send_audio_for_waypoint(self, current_task_info, yinparts, waypoint_index):
        """把点位序号换算成 yinparts 里的"排位"，再交给 sumtwo_1b0.send_yin 播报。

        ⚠ 排位插点雷：往 yin_dict 塞任何新点，其后所有点排位全体 +1，播报错位且零报错。
           新增路径点只能进 poses_dict + yin_dict2。
        """
        try:
            audio_index = yinparts.index(waypoint_index) + 1
            rospy.loginfo("发送音频 {} for 任务 '{}'".format(audio_index, current_task_info))
            sumtwo_1b0.send_yin(audio_index, current_task_info)
        except Exception as e:
            rospy.logerr("音频发送失败: {}".format(e))


    # ─────────────────────────────────────────────────────────────────────────
    # §8 兜底动作：脱困倒车 / 回扫码点
    # ─────────────────────────────────────────────────────────────────────────

    def execute_recovery_behavior(self, goal, velocity, duration):
        """脱困：取消目标 → 清 costmap → 直倒 velocity×duration → 刹停 → 重发同一目标。

        ⚠ 不跳点：重发的是同一个 goal。判据若不满足（容差严于 TEB），就变成倒车→重发→再倒车。
        ⚠ amcl_pose 为 None 时直接 return 且不重发目标（唯一会让流程断掉的分支）。
        """
        rospy.logwarn("[%s] 启动动态脱困..." % self.robot_name)
        self.move_base_client.cancel_all_goals()

        # 清除代价地图
        try:
            self.clear_costmap_srv()
        except:
            pass

        if self.amcl_pose is None:
            rospy.logwarn("无定位数据，无法执行脱困！")
            return

        twist = Twist()
        twist.linear.x = velocity
        twist.angular.z = 0.0

        start_time = rospy.Time.now()
        rate = rospy.Rate(10)

        rospy.loginfo("[%s] 开始后退，速度: %.2f, 持续时间: %.1fs..." % (self.robot_name, velocity, duration))
        while (rospy.Time.now() - start_time).to_sec() < duration and not rospy.is_shutdown():
            self.cmd_vel_pub.publish(twist)
            rate.sleep()

        # 刹车
        self.cmd_vel_pub.publish(Twist())
        rospy.sleep(0.5)

        # 刷新移动时间
        self.last_move_time = rospy.Time.now()

        # 重新发送目标
        rospy.loginfo("脱困完毕，重新下发导航点")
        self.move_base_client.send_goal(goal)
        self.board2_fix_tries = 0

    def execute_forward_to_moveside(self, forward_speed=0.2, max_angular_speed=0.5, timeout=30):
        """一趟跑完回扫码点 (0.35, 0.115, 0)：取消目标 → 发目标 → 等到达或超时 → 停车。

        超时（30s）也会往下走（cancel 后继续开窗扫码），不算流程中断。
        """

        rospy.logwarn("[{}] 开始导航到扫码点 (0.35, 0.115, 0)...".format(self.robot_name))

        # 取消当前导航目标
        self.move_base_client.cancel_all_goals()
        rospy.sleep(0.5)

        # 构建扫码点目标
        scan_goal = MoveBaseGoal()
        scan_goal.target_pose.header.frame_id = "map"
        scan_goal.target_pose.header.stamp = rospy.Time.now()
        scan_goal.target_pose.pose.position = Point(0.35, 0.115, 0.0)

        q = quaternion_from_euler(0, 0, 0.0)
        scan_goal.target_pose.pose.orientation = Quaternion(q[0], q[1], q[2], q[3])

        # 发送导航目标
        rospy.loginfo("[{}] 发送扫码点目标: x=0.35, y=0.115, yaw=0.0".format(self.robot_name))
        self.move_base_client.send_goal(scan_goal)

        # 等待到达
        rate = rospy.Rate(5)
        start_time = rospy.Time.now()

        while not rospy.is_shutdown():
            if (rospy.Time.now() - start_time).to_sec() > timeout:
                rospy.logwarn("[{}] 导航到扫码点超时({}秒)".format(self.robot_name, timeout))
                self.move_base_client.cancel_goal()
                break

            if self.is_goal_reached(scan_goal.target_pose.pose, 0.2, 0.2, 0.2):
                rospy.loginfo("[{}] 已到达扫码点！".format(self.robot_name))
                self.move_base_client.cancel_goal()
                break

            state = self.move_base_client.get_state()
            if state == GoalStatus.SUCCEEDED:
                rospy.loginfo("[{}] move_base 报告到达扫码点".format(self.robot_name))
                break

            rate.sleep()

        # 停车
        self.cmd_vel_pub.publish(Twist())
        rospy.sleep(0.5)

        self.last_move_time = rospy.Time.now()
        rospy.loginfo("[{}] 导航到扫码点完成".format(self.robot_name))


if __name__ == '__main__':
    try:
        rospy.init_node('single_robot_navigator', anonymous=False)
        navigator = SingleRobotNavigator()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Navigator node shut down.")
