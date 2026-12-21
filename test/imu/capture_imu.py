#!/usr/bin/env python3
"""Records a real IMU run: the raw ESP32 lines and what the ROS 2 stack publishes.

Sits between the ESP32 and ROS: reads the real serial port, saves every line to raw.csv and
forwards the same bytes through a virtual port to the hardware plugin. Saves /imu_broadcaster/imu
to imu.csv and /imu_broadcaster/odom to odom.csv. Stops after --seconds, or earlier when a file
named STOP appears in the output folder.

Usage (workspace sourced, nothing else using the port):
    python3 capture_imu.py <output folder> [--port /dev/ttyACM0] [--seconds 75]
Then check it with validate_odometry.py.
"""
import argparse
import math
import os
import pty
import select
import signal
import subprocess
import threading
import time
import tty

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output')
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--seconds', type=float, default=75.0)
    args = parser.parse_args()
    os.makedirs(args.output, exist_ok=True)
    path = lambda name: os.path.join(args.output, name)
    stop_file = path('STOP')
    if os.path.exists(stop_file):
        os.remove(stop_file)

    esp32 = os.open(args.port, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(esp32)
    master, slave = pty.openpty()
    tty.setraw(slave)

    raw_file = open(path('raw.csv'), 'w')
    raw_file.write('host_time_s,t_ms,ax,ay,az,gx,gy,gz\n')
    imu_file = open(path('imu.csv'), 'w')
    imu_file.write('stamp_s,ax,ay,az,gx,gy,gz\n')
    odom_file = open(path('odom.csv'), 'w')
    odom_file.write('stamp_s,x,y,yaw_rad,vx,vy,yaw_rate\n')

    rclpy.init()
    node = rclpy.create_node('imu_capture')

    def on_imu(m):
        a, g = m.linear_acceleration, m.angular_velocity
        imu_file.write(f'{stamp(m):.6f},{a.x},{a.y},{a.z},{g.x},{g.y},{g.z}\n')

    def on_odom(m):
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        yaw = 2.0 * math.atan2(q.z, q.w)
        odom_file.write(f'{stamp(m):.6f},{p.x},{p.y},{yaw},{v.linear.x},{v.linear.y},'
                        f'{v.angular.z}\n')

    node.create_subscription(Imu, '/imu_broadcaster/imu', on_imu, 100)
    node.create_subscription(Odometry, '/imu_broadcaster/odom', on_odom, 100)
    spinner = threading.Thread(target=rclpy.spin, args=(node,))
    spinner.start()

    launch = subprocess.Popen(
        ['ros2', 'launch', 'hardware_description_pkg', 'imu.launch.xml',
         'serial_port:=' + os.ttyname(slave)],
        stdout=open(path('launch.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)

    end = time.time() + args.seconds
    pending = b''
    while time.time() < end and not os.path.exists(stop_file) and launch.poll() is None:
        if not select.select([esp32], [], [], 0.1)[0]:
            continue
        data = os.read(esp32, 4096)
        os.write(master, data)  # forward unchanged to the hardware plugin
        pending += data
        *lines, pending = pending.split(b'\n')
        for line in lines:
            text = line.decode(errors='replace').strip()
            if text.count(',') == 6:
                raw_file.write(f'{time.time():.3f},{text}\n')
        raw_file.flush()

    os.killpg(launch.pid, signal.SIGINT)
    try:
        launch.wait(20)
    except subprocess.TimeoutExpired:
        os.killpg(launch.pid, signal.SIGKILL)
    rclpy.shutdown()
    spinner.join()
    for f in (raw_file, imu_file, odom_file):
        f.close()
    print('Saved raw.csv, imu.csv, odom.csv and launch.log in', args.output)


if __name__ == '__main__':
    main()
