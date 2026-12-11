#!/usr/bin/env python
# -*- coding: utf-8 -*-
# tune_points.py — 逐点调参工具(测试专用, 不用于比赛)
# 用法: rosrun turn_on_wheeltec_robot tune_points.py [任务名 如AB3] [单点超时秒]
# 前提: navigation.launch 已起, move_base 正常; new_all_1.py 主控必须没在跑
import sys, os, re, ast, math, threading
import rospy, actionlib, tf
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseWithCovarianceStamped

POSES_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'new_all_1.py')

def load_poses(path):
    with open(path) as f:
        src = f.read()
    m = re.search(r'self\.poses_dict = \{(.*?)\n        \}', src, re.S)
    if not m:
        print '[错误] 在 %s 里没找到 poses_dict' % path
        sys.exit(1)
    return ast.literal_eval('{' + m.group(1) + '}')

amcl = {'x': None, 'y': None, 'yaw': None}
def amcl_cb(msg):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    amcl['x'] = p.x
    amcl['y'] = p.y
    amcl['yaw'] = tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

def fmt(v):
    return ('%.3f' % v) if v is not None else '?'

def main():
    args = sys.argv[1:]
    poses = load_poses(POSES_SRC)
    task = None
    timeout = 60.0
    for a in args:
        if a in poses:
            task = a
        elif a.replace('.', '').isdigit():
            timeout = float(a)
    if not task:
        names = sorted(poses.keys())
        print '合法任务名:', ' '.join(names)
        task = raw_input('输入任务名: ').strip()
        while task not in poses:
            task = raw_input('任务名不在 poses_dict 里, 重输: ').strip()

    rospy.init_node('tune_points')
    rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, amcl_cb)
    client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
    print '等 move_base...'
    if not client.wait_for_server(rospy.Duration(10.0)):
        print '[错误] 连不上 /move_base, 先确认 navigation.launch 起了'
        sys.exit(1)

    wps = poses[task]
    print '==== 任务 %s 共 %d 个点 ====' % (task, len(wps))
    for i, (x, y, w) in enumerate(wps):
        print '  P%d: (%.3f, %.3f, yaw=%.3f rad = %.1f deg)' % (i + 1, x, y, w, math.degrees(w))

    i = 0
    while i < len(wps) and not rospy.is_shutdown():
        x, y, w = wps[i]
        print
        print '--- P%d (%.3f, %.3f, %.3f) ---  [回车=发这个点 / s=跳过 / q=退出]' % (i + 1, x, y, w)
        c = raw_input('> ').strip().lower()
        if c == 'q':
            break
        if c == 's':
            i += 1
            continue

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.position.z = 0.0
        q4 = tf.transformations.quaternion_from_euler(0, 0, w)
        goal.target_pose.pose.orientation.x = q4[0]
        goal.target_pose.pose.orientation.y = q4[1]
        goal.target_pose.pose.orientation.z = q4[2]
        goal.target_pose.pose.orientation.w = q4[3]
        client.send_goal(goal)

        start = rospy.Time.now()
        result = 'TIMEOUT'
        rate = rospy.Rate(2)
        while not rospy.is_shutdown():
            st = client.get_state()
            if st == actionlib.GoalStatus.SUCCEEDED:
                result = 'OK'
                break
            if st in (actionlib.GoalStatus.ABORTED, actionlib.GoalStatus.PREEMPTED,
                      actionlib.GoalStatus.REJECTED, actionlib.GoalStatus.RECALLED):
                result = str(st)
                break
            if (rospy.Time.now() - start).to_sec() > timeout:
                client.cancel_goal()
                break
            rate.sleep()

        rospy.sleep(0.5)
        if amcl['x'] is not None:
            dx = amcl['x'] - x
            dy = amcl['y'] - y
            dyaw = amcl['yaw'] - w
            while dyaw > math.pi: dyaw -= 2 * math.pi
            while dyaw < -math.pi: dyaw += 2 * math.pi
            print '实际: (%s, %s, yaw=%s)  偏差: dx=%+.3f dy=%+.3f dyaw=%+.3f  [%s]' % (
                fmt(amcl['x']), fmt(amcl['y']), fmt(amcl['yaw']), dx, dy, dyaw, result)
        else:
            print '[%s] 没收到 /amcl_pose' % result

        c = raw_input('回车=下一点 / r=重跑本点 / q=退出> ').strip().lower()
        if c == 'q':
            break
        if c != 'r':
            i += 1

    print '结束. 当前 amcl: (%s, %s, %s)' % (fmt(amcl['x']), fmt(amcl['y']), fmt(amcl['yaw']))

if __name__ == '__main__':
    main()
