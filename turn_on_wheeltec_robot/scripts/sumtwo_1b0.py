#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import os

# ===================== 音频文件配置 =====================
AUDIO_DIR = "/home/wheeltec/wheeltec_robot/src/tts_make/audio"

SAMPLE_MAP = {
    '1': 'jingmaixue',
    '2': 'tuoye',
    '3': 'zuzhi',
    '4': 'xuejiang'
}

DEST_MAP = {
    '1': 'daoda_xuechanggui',
    '2': 'daoda_tiye',
    '3': 'daoda_mianyijiance',
    '4': 'daoda_jisujianyan'
}

# ===================== 核心音频播放控制 =====================
def play_audio(filename, block=True, delay=0):
    """
    block: True代表等这句话彻底播完（含静音）才走下一步；False代表在后台播。
    delay: 配合block=False使用，强制截断静音的等待时间。
    """
    filepath = os.path.join(AUDIO_DIR, filename + ".wav")
    if os.path.exists(filepath):
        rospy.loginfo("🎙️ 正在播报: {}".format(filename))
        if block:
            os.system("aplay -q '{}'".format(filepath))
        else:
            # 加了 & 符号，让它在后台播放，不阻塞程序
            os.system("aplay -q '{}' &".format(filepath))
            if delay > 0:
                rospy.sleep(delay)
    else:
        rospy.logwarn("⚠️ 找不到音频文件: {}".format(filepath))

def play_sequence(filenames):
    """按顺序播完一串音频才返回（车必须等播报结束才能走）。

    用 (a; b) 一条 shell 而不是两次 play_audio：两段紧挨着播、不留猜出来的 delay 空档，
    总耗时 = 音频真实长度（取样句 1.92s、送达句 1.67s），不再是 1.4s 硬等 + 阻塞开销。
    """
    paths = []
    for name in filenames:
        filepath = os.path.join(AUDIO_DIR, name + ".wav")
        if os.path.exists(filepath):
            paths.append(filepath)
        else:
            rospy.logwarn("⚠️ 找不到音频文件: {}".format(filepath))
    if not paths:
        return

    rospy.loginfo("🎙️ 顺序播报: {}".format(" -> ".join(filenames)))
    body = "; ".join("aplay -q '{}'".format(p) for p in paths)
    os.system("({}) >/dev/null 2>&1".format(body))

def send_yin(l, current_task):
    task_len = len(current_task)
    if task_len not in [2, 3, 4]: return

    rospy.loginfo("触发语音节点 -> 任务: {}, 当前发声轮次: {}".format(current_task, l))

    # ================= 1. 取样区播报逻辑 =================
    if l == task_len - 1:
        names = ["qudao_{}".format(current_task[:-1])]
        if current_task[-1] in SAMPLE_MAP:
            names.append(SAMPLE_MAP[current_task[-1]])
        play_sequence(names)

        # 化验区播报已改为位置触发（x=0, y>3），不再在此处播放

    # ================= 2. 化验区终点播报逻辑 =================
    elif l == task_len:
        names = []
        if current_task[-1] in DEST_MAP:
            names.append(DEST_MAP[current_task[-1]])
        names.append("shuliang_{}".format(task_len - 1))
        play_sequence(names)