#!/usr/bin/env python3

import csv
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry


def make_pose(navigator, x, y, yaw=0.0):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()
    initial_pose = make_pose(
        navigator,
        x=8.434065972639091e-09,
        y=2.5395407103385706e-19,
        yaw=2 * math.atan2(3.010446936770088e-11, 1.0),
    )
    for _ in range(10):
        navigator.setInitialPose(initial_pose)
        time.sleep(0.5)

    csv_file = open('nav_odom.csv', 'w', newline='')
    csv_writer = csv.writer(csv_file)
    csv_writer.writerow(['t', 'x', 'y'])
    t0 = time.time()

    def odom_cb(msg):
        p = msg.pose.pose.position
        csv_writer.writerow([time.time() - t0, p.x, p.y])

    navigator.create_subscription(Odometry, '/odom', odom_cb, 10)

    navigator.waitUntilNav2Active()

    goals_raw = [
        (-2.0, 2.0, 0.0),     # угол комнаты 1 (левый-верхний)
        (2.0, 2.0, 0.0),      # угол комнаты 2 (правый-верхний)
        (-2.0, -2.0, 0.0),    # угол комнаты 3 (левый-нижний)
        (-0.55, 1.05, 0.0),   # узкий зазор между препятствиями (-1.08,1.04) и (0.0,1.05)
    ]

    results = []
    for i, (x, y, yaw) in enumerate(goals_raw):
        goal_pose = make_pose(navigator, x, y, yaw)
        print(f'--- Цель {i + 1}: ({x}, {y}) ---')
        navigator.goToPose(goal_pose)

        while not navigator.isTaskComplete():
            rclpy.spin_once(navigator, timeout_sec=0.1)

        result = navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            status = 'SUCCEEDED'
        elif result == TaskResult.CANCELED:
            status = 'CANCELED'
        elif result == TaskResult.FAILED:
            status = 'ABORTED/FAILED'
        else:
            status = f'UNKNOWN ({result})'

        print(f'Результат цели {i + 1}: {status}')
        results.append((i + 1, x, y, status))

    print('\n=== Итог по всем целям ===')
    for i, x, y, status in results:
        print(f'Цель {i} ({x}, {y}): {status}')

    csv_file.close()
    navigator.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()