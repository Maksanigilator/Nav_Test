#!/usr/bin/env python3
"""Один проезд с замером: куда просили, куда приехал по SLAM и по камере.

    ros2 run maze_nav ext_cam_step.py forward 0.5
    ros2 run maze_nav ext_cam_step.py right 0.3
    ros2 run maze_nav ext_cam_step.py turn 30        # против часовой, градусы

Цель задаётся относительно того, как робот стоит сейчас, и едет через Nav2. Команды
идут обычным путём, поэтому на пульте должен быть включён режим навигации, а
кнопка на нём остаётся аварийной остановкой. Ctrl-C отменяет цель.

Замер делается только на стоящем роботе, до проезда и после него: на остановке не
важны ни рассинхрон часов, ни качание крыши. Камера считается без привязки к
карте, смещением в её собственном кадре пола, поэтому её результату не мешают ни
пересчёты RTAB-Map, ни ошибка привязки. От доски нужно только её положение из
описания робота.

Строка на каждый проезд дописывается в CSV.
"""
import argparse
import csv
import math
import os
import signal
import sys
import time
from collections import deque
from datetime import datetime

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from tf2_ros import Buffer, TransformListener

# Больше этой дисперсии поза приблизительная, см. free_pose_std_m в ext_cam_pose.
MAX_POSE_VARIANCE = 0.0099
FRAMES = 15
STILL_M = 0.005
STILL_RAD = math.radians(0.5)
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'доехал', GoalStatus.STATUS_ABORTED: 'Nav2 отказался',
          GoalStatus.STATUS_CANCELED: 'отменено'}


def compose(a, b):
    ca, sa = math.cos(a[2]), math.sin(a[2])
    return (a[0] + ca*b[0] - sa*b[1], a[1] + sa*b[0] + ca*b[1], a[2] + b[2])


def invert(a):
    ca, sa = math.cos(a[2]), math.sin(a[2])
    return (-ca*a[0] - sa*a[1], sa*a[0] - ca*a[1], -a[2])


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def mean_pose(poses):
    a = np.asarray(poses)
    return (a[:, 0].mean(), a[:, 1].mean(),
            math.atan2(np.sin(a[:, 2]).mean(), np.cos(a[:, 2]).mean()))


def still(poses):
    a = np.asarray(poses)
    turn = np.unwrap(a[:, 2])
    return (np.ptp(a[:, 0]) < STILL_M and np.ptp(a[:, 1]) < STILL_M
            and np.ptp(turn) < STILL_RAD)


class Step(Node):
    def __init__(self):
        super().__init__('ext_cam_step')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.board = None
        self.camera = deque(maxlen=FRAMES)
        self.slam = deque(maxlen=FRAMES)
        self.plan_end = None
        self.progress = None
        self.create_subscription(PoseWithCovarianceStamped, '/ext_cam/pose',
                                 self.on_camera, 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')

    def lookup(self, parent, child):
        try:
            tf = self.buffer.lookup_transform(parent, child, rclpy.time.Time())
        except Exception:                                   # noqa: BLE001
            return None
        t = tf.transform.translation
        return (t.x, t.y, yaw_of(tf.transform.rotation))

    def on_camera(self, msg):
        if self.board is None:
            self.board = self.lookup('base_footprint', 'board_link')
        slam = self.lookup('map', 'base_footprint')
        if self.board is None or slam is None or msg.pose.covariance[0] >= MAX_POSE_VARIANCE:
            return
        pose = msg.pose.pose
        marker = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
        self.camera.append(compose(marker, invert(self.board)))
        self.slam.append(slam)

    def on_plan(self, msg):
        if msg.poses:
            end = msg.poses[-1].pose
            self.plan_end = (end.position.x, end.position.y)

    def measure(self, timeout):
        """Поза центра робота по камере и по SLAM, когда он устоялся."""
        self.camera.clear()
        self.slam.clear()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if len(self.camera) == FRAMES and still(self.camera):
                return mean_pose(self.camera), mean_pose(self.slam)
        return None

    def drive(self, goal_pose, timeout):
        """Цель в Nav2; возвращает её статус или None, если её не приняли."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(goal_pose[0])
        goal.pose.pose.position.y = float(goal_pose[1])
        goal.pose.pose.orientation.z = math.sin(goal_pose[2]/2)
        goal.pose.pose.orientation.w = math.cos(goal_pose[2]/2)

        sent = self.nav.send_goal_async(goal, feedback_callback=self.on_feedback)
        try:
            rclpy.spin_until_future_complete(self, sent, timeout_sec=10.0)
        except KeyboardInterrupt:
            # Цель уже могла уйти: дожидаемся ответа, иначе отменять нечего.
            rclpy.spin_until_future_complete(self, sent, timeout_sec=3.0)
            if sent.result() is not None:
                self.cancel(sent.result())
            raise
        handle = sent.result()
        if handle is None or not handle.accepted:
            return None
        result = handle.get_result_async()
        deadline = time.monotonic() + timeout
        said = 0.0
        try:
            while not result.done():
                rclpy.spin_once(self, timeout_sec=0.1)
                if time.monotonic() > deadline:
                    print('Время вышло, отменяю цель.')
                    self.cancel(handle)
                    return GoalStatus.STATUS_CANCELED
                if self.progress is not None and time.monotonic() - said > 2.0:
                    said = time.monotonic()
                    print(f'  едет, осталось {self.progress:.2f} м')
        except KeyboardInterrupt:
            print('\nОтменяю цель.')
            self.cancel(handle)
            raise
        return result.result().status

    def on_feedback(self, message):
        self.progress = message.feedback.distance_remaining

    def cancel(self, handle):
        future = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)


def relative(pose_start, pose_end):
    moved = compose(invert(pose_start), pose_end)
    return (moved[0], moved[1], wrap(moved[2]))


def row(name, moved, asked=None):
    text = (f'{name:<12}{moved[0]*100:+9.1f}{moved[1]*100:+9.1f}'
            f'{math.degrees(moved[2]):+9.1f}')
    if asked is not None:
        miss = math.hypot(moved[0]-asked[0], moved[1]-asked[1])
        text += f'{miss*100:9.1f}'
    return text


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('direction', choices=['forward', 'back', 'left', 'right', 'turn'])
    ap.add_argument('value', type=float, help='метры; для turn — градусы, плюс против часовой')
    ap.add_argument('-y', '--yes', action='store_true', help='не спрашивать подтверждение')
    ap.add_argument('--timeout', type=float, default=120.0, help='предел на проезд, с')
    ap.add_argument('--csv', default='/datasets/exp/steps.csv')
    args = ap.parse_args()

    asked = {'forward': (args.value, 0.0, 0.0), 'back': (-args.value, 0.0, 0.0),
             'left': (0.0, args.value, 0.0), 'right': (0.0, -args.value, 0.0),
             'turn': (0.0, 0.0, math.radians(args.value))}[args.direction]

    # СВОЙ ОБРАБОТЧИК Ctrl-C. Штатный у rclpy гасит контекст, и узел падает раньше,
    # чем успеет отменить цель: робот в этот момент продолжил бы ехать.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = Step()
    try:
        if not node.nav.wait_for_server(timeout_sec=10.0):
            print('Nav2 не отвечает: запуск должен идти с nav2:=true.')
            return 1
        print('Жду, пока робот постоит...')
        before = node.measure(20.0)
        if before is None:
            print('Нет устойчивой позы от камеры. Робот стоит и виден? Точные позы идут?')
            return 1
        camera_start, slam_start = before
        map_start = node.lookup('map', 'odom')
        target = compose(slam_start, asked)

        print(f'Цель: {args.direction} {args.value:g}, в карте ({target[0]:+.3f}, '
              f'{target[1]:+.3f}), курс {math.degrees(target[2]):+.1f}°')
        if not args.yes:
            input('Робот поедет. На пульте режим навигации? Enter — ехать, Ctrl-C — отмена. ')

        node.plan_end = None
        status = node.drive(target, args.timeout)
        if status is None:
            print('Nav2 не принял цель.')
            return 1
        node.progress = None
        print(f'Nav2: {STATUS.get(status, status)}. Жду, пока робот устоится...')

        after = node.measure(30.0)
        if after is None:
            print('Робот не устоялся или камера его не видит, замера нет.')
            return 1
        camera_end, slam_end = after
        slam = relative(slam_start, slam_end)
        camera = relative(camera_start, camera_end)

        print(f"\n{'см, °':<12}{'вперёд':>9}{'влево':>9}{'курс':>9}{'промах':>9}")
        print(row('цель', asked))
        print(row('SLAM', slam, asked))
        print(row('камера', camera, asked))
        gap = math.hypot(camera[0]-slam[0], camera[1]-slam[1])
        turn = math.degrees(wrap(camera[2]-slam[2]))
        print(f'камера − SLAM: {gap*100:.1f} см, курс {turn:+.1f}°')

        plan_gap = None
        if node.plan_end is not None:
            plan_gap = math.hypot(node.plan_end[0]-target[0], node.plan_end[1]-target[1])
            if plan_gap > 0.02:
                print(f'Внимание: маршрут кончался в {plan_gap*100:.1f} см от цели, '
                      'цель была недостижима или занята.')
        map_end = node.lookup('map', 'odom')
        map_jump = None
        if map_start is not None and map_end is not None:
            map_jump = math.hypot(map_end[0]-map_start[0], map_end[1]-map_start[1])
            if map_jump > 0.02:
                print(f'Внимание: за проезд карта пересчиталась, map → odom сдвинулся '
                      f'на {map_jump*100:.1f} см.')

        os.makedirs(os.path.dirname(args.csv), exist_ok=True)
        fresh = not os.path.exists(args.csv)
        with open(args.csv, 'a', newline='') as f:
            out = csv.writer(f)
            if fresh:
                out.writerow(['time', 'command', 'value', 'status',
                              'goal_fwd', 'goal_left', 'goal_yaw_deg',
                              'slam_fwd', 'slam_left', 'slam_yaw_deg',
                              'cam_fwd', 'cam_left', 'cam_yaw_deg',
                              'cam_minus_slam', 'plan_gap', 'map_jump'])
            out.writerow([datetime.now().isoformat(timespec='seconds'), args.direction,
                          args.value, STATUS.get(status, status),
                          *(round(v, 4) for v in asked[:2]), round(math.degrees(asked[2]), 2),
                          *(round(v, 4) for v in slam[:2]), round(math.degrees(slam[2]), 2),
                          *(round(v, 4) for v in camera[:2]), round(math.degrees(camera[2]), 2),
                          round(gap, 4),
                          '' if plan_gap is None else round(plan_gap, 4),
                          '' if map_jump is None else round(map_jump, 4)])
        print(f'Записано в {args.csv}')
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
