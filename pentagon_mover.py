#!/usr/bin/env python3

import csv
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry


def yaw_from_quaternion(q):
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

def angle_diff(a, b):
    d = a - b
    while d > math.pi:
        d -= 2 * math.pi
    while d < -math.pi:
        d += 2 * math.pi
    return d


def make_twist_stamped(node, linear_x=0.0, angular_z=0.0, frame_id='base_link'):
    msg = TwistStamped()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame_id
    msg.twist.linear.x = linear_x
    msg.twist.angular.z = angular_z
    return msg


class PentagonMover(Node):
    SIDE = 0.7                          # м, длина стороны по варианту
    EXT_ANGLE = math.radians(72.0)      # внешний угол правильного пятиугольника
    LIN_SPEED = 0.25                     # м/с (быстрее исходных 0.15, но без лишнего слипа)
    ANG_SPEED = 0.5                      # рад/с (умеренно — быстрый поворот увеличивает проскальзывание)
    DIST_TOL = 0.02                     # м
    ANG_TOL = math.radians(2.0)         # рад
    PAUSE_DURATION = 0.4                # сек, пауза для "успокоения" физики между манёврами

    def __init__(self):
        super().__init__('pentagon_mover')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        self.x = self.y = self.yaw = None
        self.start_x = self.start_y = None
        self.seg_start_x = self.seg_start_y = None
        self.seg_start_yaw = None

        self.state = 'INIT'
        self.side_count = 0
        self.target_sides = 5
        self.pause_start_time = None
        self.next_state_after_pause = None

        self.csv_file = open('pentagon_odom.csv', 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['t', 'x', 'y', 'yaw'])
        self.t0 = time.time()

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Гц

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if not self.csv_file.closed:
            self.csv_writer.writerow([time.time() - self.t0, self.x, self.y, self.yaw])

    def _start_pause(self, next_state):
        self.pause_start_time = time.time()
        self.next_state_after_pause = next_state
        self.state = 'PAUSE'

    def control_loop(self):
        if self.x is None:
            return  # ждём первое сообщение /odom

        if self.state == 'INIT':
            self.start_x, self.start_y = self.x, self.y
            self.seg_start_x, self.seg_start_y = self.x, self.y
            self.state = 'FORWARD'
            self.get_logger().info('Старт. Едем по стороне 1/5')

        elif self.state == 'FORWARD':
            traveled = math.hypot(self.x - self.seg_start_x, self.y - self.seg_start_y)
            if traveled < self.SIDE - self.DIST_TOL:
                self.pub.publish(make_twist_stamped(self, linear_x=self.LIN_SPEED))
            else:
                self.pub.publish(make_twist_stamped(self))  # стоп
                self.side_count += 1
                if self.side_count >= self.target_sides:
                    self.state = 'DONE'
                else:
                    self.seg_start_yaw = self.yaw
                    self._start_pause('TURN')
                    self.get_logger().info(f'Сторона {self.side_count} готова. Пауза перед поворотом')

        elif self.state == 'TURN':
            turned = angle_diff(self.yaw, self.seg_start_yaw)
            if abs(turned) < self.EXT_ANGLE - self.ANG_TOL:
                self.pub.publish(make_twist_stamped(self, angular_z=self.ANG_SPEED))
            else:
                self.pub.publish(make_twist_stamped(self))
                self.seg_start_x, self.seg_start_y = self.x, self.y
                self.get_logger().info(
                    f'Фактический угол поворота: {math.degrees(turned):.1f}° (цель: 72°)')
                self._start_pause('FORWARD')
                self.get_logger().info(f'Поворот готов. Пауза перед стороной {self.side_count + 1}/5')

        elif self.state == 'PAUSE':
            self.pub.publish(make_twist_stamped(self))  # стоим на месте, скорость 0
            if time.time() - self.pause_start_time >= self.PAUSE_DURATION:
                self.state = self.next_state_after_pause
                if self.state == 'FORWARD':
                    self.get_logger().info(f'Едем по стороне {self.side_count + 1}/5')
                else:
                    self.get_logger().info('Поворот')

        elif self.state == 'DONE':
            self.pub.publish(make_twist_stamped(self))
            err = math.hypot(self.x - self.start_x, self.y - self.start_y)
            self.get_logger().info(f'Пятиугольник завершён. Отклонение от старта: {err:.3f} м')
            self.csv_file.close()
            self.timer.cancel()


def main():
    rclpy.init()
    node = PentagonMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()