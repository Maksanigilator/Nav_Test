#!/usr/bin/env python3
"""График прогона из записи: где был маркер, где робот по камере и по SLAM.

В записи лежит сырьё: /ext_cam/pose — поза МАРКЕРА, /tf — поза РОБОТА по SLAM.
Робот по камере в запись не нужен: он считается здесь из маркера и положения
доски. Поэтому одну и ту же запись можно пересчитать с другим положением доски.

    ./ext_cam_plot.py /datasets/exp/hand_03 \
        --board "URDF" -0.3906 0.2203 180 --board "подгонка" 0.30 -0.32 180

Привязка кадра камеры к карте делается как в ext_cam_anchor: один раз, по первым
кадрам записи, поэтому на старте робот должен стоять. Рядом с записью появляется
<имя записи>.png.
"""
import argparse
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

SURFACE = '#fcfcfb'
TEXT = '#0b0b0b'
MUTED = '#52514e'
GRID = '#e4e3df'
# Цвет закреплён за величиной и на всех панелях один и тот же.
SLAM, ROBOT, MARKER = '#2a78d6', '#eb6834', '#898781'
# Как в ext_cam_anchor. Больше брать нельзя: камера иногда даёт всего 2 кадра в
# секунду, и привязка захватила бы начало движения.
START_FRAMES = 10
# Больше этой дисперсии поза приблизительная, см. free_pose_std_m в ext_cam_pose.
MAX_POSE_VARIANCE = 0.0099


def yaw_of(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def compose(a, b):
    ca, sa = np.cos(a[2]), np.sin(a[2])
    return (a[0] + ca*b[0] - sa*b[1], a[1] + sa*b[0] + ca*b[1], a[2] + b[2])


def invert(a):
    ca, sa = np.cos(a[2]), np.sin(a[2])
    return (-ca*a[0] - sa*a[1], sa*a[0] - ca*a[1], -a[2])


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    marker, base, odom = [], [], []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        stamp /= 1e9
        if topic == '/ext_cam/pose':
            msg = deserialize_message(data, PoseWithCovarianceStamped)
            pose = msg.pose.pose
            if msg.pose.covariance[0] < MAX_POSE_VARIANCE:
                marker.append((stamp, pose.position.x, pose.position.y,
                               yaw_of(pose.orientation)))
        elif topic == '/tf':
            for item in deserialize_message(data, TFMessage).transforms:
                t = item.transform
                row = (stamp, t.translation.x, t.translation.y, yaw_of(t.rotation))
                if item.child_frame_id == 'base_footprint':
                    base.append(row)
                elif item.child_frame_id == 'odom':
                    odom.append(row)
    return tuple(np.array(sorted(rows)) for rows in (marker, base, odom))


def at_times(rows, times):
    return (np.interp(times, rows[:, 0], rows[:, 1]),
            np.interp(times, rows[:, 0], rows[:, 2]),
            np.interp(times, rows[:, 0], np.unwrap(rows[:, 3])))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--board', action='append', nargs=4, required=True,
                    metavar=('NAME', 'X', 'Y', 'YAW'),
                    help='положение доски от центра робота, м; курс, градусы')
    args = ap.parse_args()

    marker, base, odom = read_bag(args.bag)
    times = marker[:, 0]
    # SLAM на моменты приёма кадров камеры: map -> odom -> base_footprint.
    slam = compose(at_times(odom, times), at_times(base, times))
    floor = (marker[:, 1], marker[:, 2], np.unwrap(marker[:, 3]))
    seconds = times - times[0]

    def start(pose):
        n = START_FRAMES
        return (pose[0][:n].mean(), pose[1][:n].mean(),
                math.atan2(np.sin(pose[2][:n]).mean(), np.cos(pose[2][:n]).mean()))

    boards = [(name, (float(x), float(y), math.radians(float(yaw))))
              for name, x, y, yaw in args.board]
    plt.rcParams.update({
        'font.size': 10, 'text.color': TEXT, 'axes.labelcolor': MUTED,
        'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.edgecolor': GRID,
        'axes.facecolor': SURFACE, 'figure.facecolor': SURFACE})
    fig = plt.figure(figsize=(max(7.5, 5.2*len(boards)), 10.5), constrained_layout=True)
    fig.suptitle(os.path.basename(os.path.normpath(args.bag)), fontsize=13, x=0.01, ha='left')
    grid = fig.add_gridspec(3, len(boards), height_ratios=[3, 1.2, 1.2])

    top = [fig.add_subplot(grid[0, i]) for i in range(len(boards))]
    for ax, (name, board) in zip(top, boards):
        anchor = compose(compose(start(slam), board), invert(start(floor)))
        marker_map = compose(anchor, floor)
        robot = compose(marker_map, invert(board))
        ax.plot(marker_map[0], marker_map[1], color=MARKER, lw=1.5, label='маркер (сырая поза)')
        ax.plot(slam[0], slam[1], color=SLAM, lw=2, label='робот по SLAM')
        ax.plot(robot[0], robot[1], color=ROBOT, lw=2, label='робот по камере')
        ax.plot(slam[0][0], slam[1][0], 'o', color=TEXT, ms=8, label='старт')
        ax.set_title(f'{name}: доска ({board[0]:+.2f}, {board[1]:+.2f}), '
                     f'{math.degrees(board[2]):.0f}°', fontsize=11, loc='left')
        ax.set_xlabel('x в карте, м')
        ax.set_ylabel('y в карте, м')
        ax.set_aspect('equal', adjustable='datalim')
        ax.grid(color=GRID, lw=0.8)
        ax.legend(frameon=False, fontsize=9, loc='best')

    lower = fig.add_subplot(grid[1, :])
    turn = fig.add_subplot(grid[2, :], sharex=lower)
    # Варианты различаются подписью и штрихом. Сдвиг и курс — разные величины,
    # поэтому у каждой своя панель.
    for (name, board), style in zip(boards, ('-', '--', ':')):
        anchor = compose(compose(start(slam), board), invert(start(floor)))
        robot = compose(compose(anchor, floor), invert(board))
        gap = np.hypot(robot[0]-slam[0], robot[1]-slam[1])*100
        heading = np.degrees(np.arctan2(np.sin(robot[2]-slam[2]), np.cos(robot[2]-slam[2])))
        lower.plot(seconds, gap, color=ROBOT, lw=2, ls=style, label=name)
        turn.plot(seconds, heading, color=ROBOT, lw=2, ls=style, label=name)
        print(f'{name}: расхождение медиана {np.median(gap):.1f} см, '
              f'95% {np.percentile(gap, 95):.1f} см, макс {gap.max():.1f} см; '
              f'курс в конце {heading[-1]:+.1f}°')
    lower.set_ylabel('камера − SLAM, см')
    lower.set_ylim(bottom=0)
    lower.grid(color=GRID, lw=0.8)
    lower.legend(frameon=False, fontsize=9, loc='upper left')
    turn.set_xlabel('время, с')
    turn.set_ylabel('камера − SLAM, курс, °')
    turn.axhline(0, color=MUTED, lw=0.8)
    turn.grid(color=GRID, lw=0.8)

    out = os.path.normpath(args.bag) + '.png'
    fig.savefig(out, dpi=130)
    print('записано', out)


if __name__ == '__main__':
    main()
