#!/usr/bin/env python3
"""
R3 PLUS Ackermann Driver Node

Publishes:
  /vel_raw      - Raw velocity from encoders (Twist)
  /odom         - Odometry integrated from Vx (Odometry)
  /imu          - IMU data: orientation + angular_vel + linear_accel (Imu)
  /battery      - Battery voltage (Float32)

Subscribes:
  /cmd_vel      - Ackermann motion command (Twist)

Services:
  /set_led      - RGB LED effect control (SetLED)
  /set_beep     - Buzzer control (SetBeep)

Parameters (from r3plus.yaml):
  serial_port     - Serial port path
  serial_baud     - Baud rate
  car_type        - Chassis type (5=Ackermann)
  akm_servo_mid   - Steering servo center angle (degrees)
  loop_rate       - Sensor read loop rate (Hz)
  odom_frame      - Odometry frame ID
  base_frame      - Base link frame ID
  imu_frame       - IMU frame ID
  speed_limit     - Max forward speed (mm/s)
  steer_limit     - Max steering angle (degrees)
"""

import math
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.callback_groups import ReentrantCallbackGroup

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster

from Rosmaster_Lib import Rosmaster


class R3PlusDriver(Node):
    def __init__(self):
        super().__init__('r3plus_driver')

        # --- Parameters ---
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('serial_baud', 115200)
        self.declare_parameter('car_type', 5)
        self.declare_parameter('akm_servo_mid', 130)
        self.declare_parameter('loop_rate', 20.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('speed_limit', 1560)   # mm/s
        self.declare_parameter('steer_limit', 30)      # degrees

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('serial_baud').value
        self.speed_limit = self.get_parameter('speed_limit').value
        self.steer_limit = self.get_parameter('steer_limit').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        akm_mid = self.get_parameter('akm_servo_mid').value

        # --- Serial connection ---
        self.get_logger().info(f'Connecting: {port} @ {baud}')
        self.bot = Rosmaster(com=port, debug=False)
        self.bot.create_receive_threading()
        time.sleep(0.2)

        # Set default steering servo center angle
        self.bot.set_akm_default_angle(akm_mid, forever=False)
        self.get_logger().info(f'Servo center set: {akm_mid} deg')

        # --- State ---
        self._vx = 0.0
        self._vy = 0.0
        self._vz = 0.0
        self._ax = 0.0
        self._ay = 0.0
        self._az = 0.0
        self._gx = 0.0
        self._gy = 0.0
        self._gz = 0.0
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._bat = 0.0
        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_th = 0.0
        self._last_time = self.get_clock().now()

        cb_group = ReentrantCallbackGroup()

        # --- Publishers ---
        self.vel_pub = self.create_publisher(Twist, 'vel_raw', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu', 10)
        self.bat_pub = self.create_publisher(Float32, 'battery', 10)

        # --- Subscriber ---
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel', self.cmd_cb, 10, callback_group=cb_group)

        # --- TF Broadcaster ---
        self.tf_broadcaster = TransformBroadcaster(self)

        # --- Services ---
        self.create_service(SetBool, 'set_beep', self.beep_cb)

        # --- Timer ---
        rate = self.get_parameter('loop_rate').value
        self.timer = self.create_timer(1.0 / rate, self.loop, callback_group=cb_group)

        self.get_logger().info('R3Plus driver started')

    # ==================== cmd_vel callback ====================
    def cmd_cb(self, msg: Twist):
        vx = max(min(msg.linear.x, self.speed_limit / 1000.0), -self.speed_limit / 1000.0)
        steer = max(min(msg.angular.z, self.steer_limit), -self.steer_limit)
        self.bot.set_car_motion(vx, steer, 0)

    # ==================== Beep service ====================
    def beep_cb(self, request, response):
        duration = 100 if request.data else 0
        self.bot.set_beep(duration)
        response.success = True
        return response

    # ==================== Main read loop =====================
    def loop(self):
        now = self.get_clock().now()
        dt = (now - self._last_time).nanoseconds / 1e9
        self._last_time = now

        # Read sensors
        self._vx, self._vy, self._vz = self.bot.get_motion_data()
        self._ax, self._ay, self._az = self.bot.get_accelerometer_data()
        self._gx, self._gy, self._gz = self.bot.get_gyroscope_data()
        self._roll, self._pitch, self._yaw = self.bot.get_imu_attitude_data(ToAngle=False)
        self._bat = self.bot.get_battery_voltage()

        self.publish_vel()
        self.publish_odom(dt)
        self.publish_imu(now)
        self.publish_battery()

    # ==================== Publishers =========================
    def publish_vel(self):
        msg = Twist()
        msg.linear.x = self._vx
        msg.angular.z = self._vz
        self.vel_pub.publish(msg)

    def publish_odom(self, dt):
        if dt <= 0 or dt > 0.5:
            return

        vx = self._vx
        omega = self._vz
        delta_x = vx * math.cos(self._odom_th) * dt
        delta_y = vx * math.sin(self._odom_th) * dt
        delta_th = omega * dt

        self._odom_x += delta_x
        self._odom_y += delta_y
        self._odom_th += delta_th

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self._odom_x
        msg.pose.pose.position.y = self._odom_y
        msg.pose.pose.position.z = 0.0
        qz = math.sin(self._odom_th / 2.0)
        qw = math.cos(self._odom_th / 2.0)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = vx
        msg.twist.twist.angular.z = omega
        self.odom_pub.publish(msg)

        # TF
        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = self._odom_x
        tf_msg.transform.translation.y = self._odom_y
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)

    def publish_imu(self, now):
        msg = Imu()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.imu_frame

        msg.orientation.w = math.cos(self._roll/2)*math.cos(self._pitch/2)*math.cos(self._yaw/2) \
                           + math.sin(self._roll/2)*math.sin(self._pitch/2)*math.sin(self._yaw/2)
        msg.orientation.x = math.sin(self._roll/2)*math.cos(self._pitch/2)*math.cos(self._yaw/2) \
                           - math.cos(self._roll/2)*math.sin(self._pitch/2)*math.sin(self._yaw/2)
        msg.orientation.y = math.cos(self._roll/2)*math.sin(self._pitch/2)*math.cos(self._yaw/2) \
                           + math.sin(self._roll/2)*math.cos(self._pitch/2)*math.sin(self._yaw/2)
        msg.orientation.z = math.cos(self._roll/2)*math.cos(self._pitch/2)*math.sin(self._yaw/2) \
                           - math.sin(self._roll/2)*math.sin(self._pitch/2)*math.cos(self._yaw/2)

        msg.angular_velocity.x = self._gx
        msg.angular_velocity.y = self._gy
        msg.angular_velocity.z = self._gz

        msg.linear_acceleration.x = self._ax
        msg.linear_acceleration.y = self._ay
        msg.linear_acceleration.z = self._az

        # covariance: orientation unknown, velocity/accel from sensor
        msg.orientation_covariance[0] = 0.01
        msg.orientation_covariance[4] = 0.01
        msg.orientation_covariance[8] = 0.01
        msg.angular_velocity_covariance[0] = 0.02
        msg.angular_velocity_covariance[4] = 0.02
        msg.angular_velocity_covariance[8] = 0.02
        msg.linear_acceleration_covariance[0] = 0.1
        msg.linear_acceleration_covariance[4] = 0.1
        msg.linear_acceleration_covariance[8] = 0.1

        self.imu_pub.publish(msg)

    def publish_battery(self):
        msg = Float32()
        msg.data = self._bat
        self.bat_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = R3PlusDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.bot.set_car_motion(0, 0, 0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
