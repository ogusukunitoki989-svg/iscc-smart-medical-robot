#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""手动任务下发器：不扫板一，直接把任务名发给 new_all_1.py 调车用。

用法(车上):
    cd ~/wheeltec_robot/src/turn_on_wheeltec_robot/scripts
    python direct_task.py

原理: 导航器的 qr_task_callback 订阅 /car1/erweima_shibie/result，
消息体是 JSON 数组字符串(如 '["A1","BC2"]')，任何消息都会直接入队。
本脚本就往这个话题发同样的 JSON —— 对导航器来说和扫码结果完全一样。

注意:
  - 同名任务在同一趟里只入队一次(导航器去重)，想重复发同一个任务名，
    等它跑完(队列里已没有它)再发。
  - 导航器USE_QR_SCAN 开关保持 True 也能用；相机/识别节点起不起都无所谓。
  - 支持干扰样本 GANRAO1 ~ GANRAO4。
"""

import json
import sys

import rospy
from std_msgs.msg import String

TOPIC = "/car1/erweima_shibie/result"
LEGAL_TASKS = [
    "A1", "A2", "A3", "A4",
    "B1", "B2", "B3", "B4",
    "C1", "C2", "C3", "C4",
    "AB1", "AB2", "AB3", "AB4",
    "AC1", "AC2", "AC3", "AC4",
    "BC1", "BC2", "BC3", "BC4",
    "ABC1", "ABC2", "ABC3", "ABC4",
]


def is_legal(name):
    if name in LEGAL_TASKS:
        return True
    if name.startswith("GANRAO") and name[6:].isdigit() and 1 <= int(name[6:]) <= 4:
        return True
    return False


def parse_names(line):
    raw = line.replace(u"，", " ").replace(",", " ").replace(";", " ").split()
    names = [n.strip().upper() for n in raw if n.strip()]
    bad = [n for n in names if not is_legal(n)]
    return names, bad


try:
    input_fn = raw_input  # python2
except NameError:
    input_fn = input      # python3


def main():
    rospy.init_node("direct_task_injector", anonymous=True, disable_signals=True)
    pub = rospy.Publisher(TOPIC, String, queue_size=1)
    # 等 publisher 与 master 建立连接，避免第一条消息发空
    rospy.sleep(0.5)

    print("=" * 60)
    print(u"手动任务下发器  ->  {}".format(TOPIC))
    print(u"合法任务名: {}".format(" ".join(LEGAL_TASKS)))
    print(u"干扰样本:   GANRAO1 ~ GANRAO4")
    print(u"输入任务名(空格/逗号分隔)回车下发，list 查看列表，q 退出")
    print("=" * 60)

    while not rospy.is_shutdown():
        try:
            line = input_fn(u">>> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not line:
            continue
        if line.lower() in ("q", "quit", "exit"):
            break
        if line.lower() == "list":
            print(u"合法任务名: {}".format(" ".join(LEGAL_TASKS)))
            continue

        names, bad = parse_names(line)
        for n in bad:
            print(u"[拒绝] {} 不是合法任务名(看 list)".format(n))
        names = [n for n in names if n not in bad]
        if not names:
            continue

        pub.publish(String(data=json.dumps(names)))
        print(u"[已下发] {}   (队列里有同名任务时会被导航器去重)".format(json.dumps(names)))

    print(u"退出")


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
