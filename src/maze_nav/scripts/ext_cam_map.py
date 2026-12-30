#!/usr/bin/env python3
"""Карта для Nav2: карта RTAB-Map плюс стенки от внешней камеры.

    /map + /ext_cam/grid -> /map_bounded

Граница приходит в кадре пола внешней камеры, карта — в map. Связь между ними
даёт ext_cam_anchor. Всё, что по границе занято, в выходной карте занято; внутри
границы остаётся то, что знает RTAB-Map. Заново карта собирается при каждом её
обновлении, поэтому пересчёт RTAB-Map стенки не двигает: они привязаны к полу.

Отдельный узел, а не второй статический слой костмапа. Неподвижный костмап
подгоняет свой размер под карту статического слоя, и два таких слоя спорили бы
за него. А фильтр запретных зон применяется уже после раздувания, и робот
прижимался бы к стенке вплотную. Здесь стенка для Nav2 — обычная часть карты,
и раздувается как всё остальное.

Пока границы или привязки нет, карта проходит без изменений, поэтому запуск без
внешней камеры работает как обычно.

Заодно отдаёт /costmap_view — глобальный костмап для глаз: RViz рисует неизвестные
клетки сплошным серо-зелёным квадратом, а здесь они прозрачны.
"""
import math
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def bounded(slam, walls, tx, ty, yaw):
    """Карта slam со стенками walls; (tx, ty, yaw) — поза кадра стенок в кадре карты."""
    res = slam.info.resolution
    map_x, map_y = slam.info.origin.position.x, slam.info.origin.position.y
    c, s = math.cos(yaw), math.sin(yaw)

    # Углы границы в кадре карты: выходная карта накрывает и её, иначе стенки
    # там, куда камера робота ещё не смотрела, просто не попали бы в костмап.
    wres = walls.info.resolution
    wx, wy = walls.info.origin.position.x, walls.info.origin.position.y
    wide, high = walls.info.width*wres, walls.info.height*wres
    px = np.array([wx, wx+wide, wx, wx+wide])
    py = np.array([wy, wy, wy+high, wy+high])
    xs, ys = tx + c*px - s*py, ty + s*px + c*py

    # Сетка та же, что у карты: только целые сдвиги, без пересчёта ячеек.
    left = math.floor((min(xs.min(), map_x) - map_x)/res)
    down = math.floor((min(ys.min(), map_y) - map_y)/res)
    right = math.ceil((max(xs.max(), map_x + slam.info.width*res) - map_x)/res)
    up = math.ceil((max(ys.max(), map_y + slam.info.height*res) - map_y)/res)
    width, height = right - left, up - down

    data = np.full((height, width), -1, np.int8)
    data[-down:-down + slam.info.height, -left:-left + slam.info.width] = \
        np.asarray(slam.data, np.int8).reshape(slam.info.height, slam.info.width)

    # Центр каждой ячейки переводим в кадр стенок и смотрим, что там.
    gx, gy = np.meshgrid(map_x + (left + np.arange(width) + 0.5)*res,
                         map_y + (down + np.arange(height) + 0.5)*res)
    dx, dy = gx - tx, gy - ty
    col = np.floor((c*dx + s*dy - wx)/wres).astype(int)
    row = np.floor((-s*dx + c*dy - wy)/wres).astype(int)
    known = ((col >= 0) & (col < walls.info.width)
             & (row >= 0) & (row < walls.info.height))
    wall = np.asarray(walls.data, np.int8).reshape(walls.info.height, walls.info.width)
    occupied = np.zeros_like(known)
    occupied[known] = wall[row[known], col[known]] >= 50
    data[occupied] = 100

    out = OccupancyGrid()
    out.header = slam.header
    out.info = slam.info
    out.info.width, out.info.height = width, height
    out.info.origin.position.x = map_x + left*res
    out.info.origin.position.y = map_y + down*res
    out.data = data.ravel().tolist()
    return out


class MapBounds(Node):
    def __init__(self):
        super().__init__('ext_cam_map')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.slam = None
        self.walls = None
        self.applied = False

        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, '/map_bounded', qos)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_subscription(OccupancyGrid, '/ext_cam/grid', self.on_walls, qos)
        self.view_pub = self.create_publisher(OccupancyGrid, '/costmap_view', qos)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 self.on_costmap, qos)
        # Привязка появляется после первых кадров камеры, а карта может в это
        # время не обновляться: проверяем сами, пока стенки не применятся.
        self.create_timer(1.0, self.on_tick)

    def on_map(self, msg):
        self.slam = msg
        self.publish()

    def on_walls(self, msg):
        self.walls = msg
        self.publish()

    def on_tick(self):
        if self.walls is not None and not self.applied:
            self.publish()

    def on_costmap(self, msg):
        msg.data = np.maximum(np.asarray(msg.data, np.int8), 0).tolist()
        self.view_pub.publish(msg)

    def publish(self):
        if self.slam is None:
            return
        if self.walls is None:
            self.pub.publish(self.slam)
            return
        try:
            tf = self.buffer.lookup_transform(
                self.slam.header.frame_id, self.walls.header.frame_id,
                rclpy.time.Time())
        except Exception:                                   # noqa: BLE001
            self.pub.publish(self.slam)
            return
        t = tf.transform.translation
        self.pub.publish(bounded(self.slam, self.walls, t.x, t.y,
                                 yaw_of(tf.transform.rotation)))
        if not self.applied:
            self.applied = True
            self.get_logger().info('Стенки от внешней камеры добавлены в карту Nav2.')


def main():
    rclpy.init()
    node = MapBounds()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
