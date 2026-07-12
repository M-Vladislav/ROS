#!/usr/bin/env python3

import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid


class MapGrabber(Node):
    def __init__(self):
        super().__init__('map_grabber')
        self.map_msg = None
        self.sub = self.create_subscription(OccupancyGrid, '/map', self.cb, 1)

    def cb(self, msg):
        self.map_msg = msg


def load_traj(path):
    xs, ys = [], []
    with open(path) as f:
        reader = csv.DictReader(f)
        for row in reader:
            xs.append(float(row['x']))
            ys.append(float(row['y']))
    return xs, ys


def main():
    rclpy.init()
    node = MapGrabber()
    while node.map_msg is None:
        rclpy.spin_once(node, timeout_sec=0.5)

    msg = node.map_msg
    w, h = msg.info.width, msg.info.height
    res = msg.info.resolution
    ox, oy = msg.info.origin.position.x, msg.info.origin.position.y

    grid = np.array(msg.data, dtype=np.int8).reshape((h, w))
    extent = [ox, ox + w * res, oy, oy + h * res]

    plt.figure(figsize=(7, 7))
    plt.imshow(grid, cmap='gray_r', origin='lower', extent=extent, vmin=-1, vmax=100)

    goals = [(-2.0, 2.0), (2.0, 2.0), (-2.0, -2.0), (-0.55, 1.05)]
    gx, gy = zip(*goals)
    plt.plot(gx, gy, 'r*', markersize=15, label='Цели')

    xs, ys = load_traj('nav_odom.csv')
    plt.plot(xs, ys, '-b', linewidth=1.5, label='Траектория робота')

    plt.legend()
    plt.xlabel('x, м')
    plt.ylabel('y, м')
    plt.title('Карта (/map) + цели + траектория')
    plt.savefig('map_and_trajectory.png', dpi=150)
    print('Сохранено в map_and_trajectory.png')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()