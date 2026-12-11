#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import os

def play_connected_no_lib():
    # 1. 初始化一个 ROS 节点 (即便不需要通信也需要，否则 rospy 报错)
    rospy.init_node('connected_audio_player', anonymous=True)
    
    # 2. 音频文件夹基础路径
    base_path = "/home/wheeltec/wheeltec_robot/src/turn_on_wheeltec_robot/audio/"
    
    # 3. 定义你要按顺序播放的语音块（对应你的 wav 文件名）
    # 逻辑：取到 + A + 窗口中的 + 唾液 + 样本
    sequence = ["qudao", "A", "chuangkouzhongde", "tuoye", "yangben"]
    
    # 4. 构造完整路径并用空格连接
    # aplay 能够识别连续的文件参数并按顺序衔接播放
    full_paths = []
    for name in sequence:
        full_paths.append("'%s%s.wav'" % (base_path, name))
    
    # 5. 执行命令
    cmd = "aplay -q %s" % (" ".join(full_paths))
    
    rospy.loginfo("正在发送连贯播放指令...")
    # os.system 会挂起等待命令执行完毕，确保顺序
    os.system(cmd)
    rospy.loginfo("播放完毕。")

if __name__ == '__main__':
    try:
        play_connected_no_lib()
    except rospy.ROSInterruptException:
        pass
