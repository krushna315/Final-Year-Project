#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge
import cv2
import numpy as np


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class RowNavigator(Node):
    def __init__(self):
        super().__init__('row_navigator')

        # Publishers and Subscribers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        self.bridge = CvBridge()

        # Controller Parameters (reduced steady speed for clear detection & spraying)
        self.forward_speed = 0.24   # m/s along crop rows
        self.kp_vis = 0.0012        # Visual aisle-centering gain
        self.kp_yaw = 1.2           # Heading stabilizer gain
        self.lane_shift = 0.60      # m lateral shift on headland U-turn (1 aisle = 0.60 m)

        # True Gazebo chassis odometry (from OdometryPublisher)
        self.odom_received = False
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0

        # State Machine:
        # 0: LANE_FOLLOW
        # 1: CLEARING_CROPS (drive straight past last plants onto headland)
        # 2: TURN_90_A      (in-place 90 deg pivot onto headland)
        # 3: SHIFT_LANE     (drive straight 0.60 m to adjacent lane)
        # 4: TURN_90_B      (in-place 90 deg pivot into return lane)
        # 5: SEEK_LANE      (drive straight until return-lane crops appear)
        self.state = 0
        self.no_row_frames = 0
        self.state_start_time = 0.0
        self.start_x = 0.0
        self.start_y = 0.0
        self.target_yaw = 0.0       # 0.0 on forward lanes (+X), pi on return lanes (-X)
        self.turn_target_yaw = 0.0
        self.target_lane_y = -0.30
        self.turn_dir = 1.0         # +1 = left (+Y shift), alternates each lane end

        self.enabled = True
        self.get_logger().info("Row Navigator: LANE_FOLLOW mode activated.")

    def odom_callback(self, msg):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.odom_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_received = True

    def image_callback(self, msg):
        if not self.enabled:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"CvBridge error: {e}")
            return

        h, w, _ = cv_image.shape

        # Segment green crop rows in the bottom 35% of the image within the inner
        # corridor [140..500] px (isolates the two flanking rows of the current aisle).
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        lower_green = np.array([30, 30, 30])
        upper_green = np.array([90, 255, 255])
        mask = cv2.inRange(hsv, lower_green, upper_green)

        roi = mask[int(h * 0.65):h, :]
        roi_h, roi_w = roi.shape
        roi_cx = roi_w / 2.0
        margin = 140

        left_band = roi[:, margin:int(roi_cx)]
        right_band = roi[:, int(roi_cx):roi_w - margin]

        M_left = cv2.moments(left_band)
        M_right = cv2.moments(right_band)

        left_detected = M_left['m00'] > 2500
        right_detected = M_right['m00'] > 2500

        u_left = (M_left['m10'] / M_left['m00']) + margin if left_detected else None
        u_right = (M_right['m10'] / M_right['m00']) + roi_cx if right_detected else None

        current_time = self.get_clock().now().nanoseconds / 1e9
        twist = Twist()

        if self.state == 0:  # LANE_FOLLOW
            if not left_detected and not right_detected:
                self.no_row_frames += 1
            else:
                self.no_row_frames = 0

            if self.no_row_frames > 15:
                self.state = 1
                self.state_start_time = current_time
                self.start_x = self.odom_x
                self.start_y = self.odom_y
                self.target_lane_y = self.odom_y + self.turn_dir * self.lane_shift
                self.get_logger().info(f"End of lane detected at x={self.odom_x:.2f}! Clearing crops...")
            else:
                if u_left is not None and u_right is not None:
                    u_mid = (u_left + u_right) / 2.0
                    vis_error = roi_cx - u_mid
                elif u_left is not None:
                    vis_error = roi_cx - (u_left + 120.0)
                elif u_right is not None:
                    vis_error = roi_cx - (u_right - 120.0)
                else:
                    vis_error = 0.0

                yaw_error = normalize_angle(self.target_yaw - self.odom_yaw) if self.odom_received else 0.0
                twist.linear.x = self.forward_speed
                steering = self.kp_yaw * yaw_error + self.kp_vis * vis_error
                twist.angular.z = float(np.clip(steering, -0.35, 0.35))

        elif self.state == 1:  # CLEARING_CROPS
            # Drive straight 0.85 m past last row sighting so rear boom clears the crops
            yaw_error = normalize_angle(self.target_yaw - self.odom_yaw) if self.odom_received else 0.0
            twist.linear.x = self.forward_speed
            twist.angular.z = float(np.clip(self.kp_yaw * yaw_error, -0.25, 0.25))
            dist_cleared = math.hypot(self.odom_x - self.start_x, self.odom_y - self.start_y)
            if (self.odom_received and dist_cleared > 0.85) or (current_time - self.state_start_time > 8.0):
                self.state = 2
                self.state_start_time = current_time
                self.turn_target_yaw = normalize_angle(self.target_yaw + self.turn_dir * (math.pi / 2.0))
                direction = "left" if self.turn_dir > 0 else "right"
                self.get_logger().info(f"Turning 90 deg {direction} onto headland...")

        elif self.state == 2:  # TURN_90_A
            yaw_err = normalize_angle(self.turn_target_yaw - self.odom_yaw)
            if abs(yaw_err) < 0.06 or (current_time - self.state_start_time > 12.0):
                self.state = 3
                self.state_start_time = current_time
                self.get_logger().info(f"Shifting across headland to y={self.target_lane_y:.2f}...")
            else:
                twist.linear.x = 0.0
                twist.angular.z = float(np.clip(1.4 * yaw_err, -0.60, 0.60))
                if abs(twist.angular.z) < 0.35:
                    twist.angular.z = math.copysign(0.35, yaw_err)

        elif self.state == 3:  # SHIFT_LANE
            yaw_err = normalize_angle(self.turn_target_yaw - self.odom_yaw)
            # Compensate for ~0.36 m rear-pivot Y swing during TURN_90_B
            shift_stop_y = self.target_lane_y + self.turn_dir * 0.36
            remaining = self.turn_dir * (shift_stop_y - self.odom_y)
            if remaining <= 0.04 or (current_time - self.state_start_time > 8.0):
                self.state = 4
                self.state_start_time = current_time
                self.target_yaw = normalize_angle(self.target_yaw + math.pi)
                self.get_logger().info("Turning 90 deg into return lane...")
            else:
                twist.linear.x = 0.18
                twist.angular.z = float(np.clip(self.kp_yaw * yaw_err, -0.25, 0.25))

        elif self.state == 4:  # TURN_90_B
            yaw_err = normalize_angle(self.target_yaw - self.odom_yaw)
            if abs(yaw_err) < 0.06 or (current_time - self.state_start_time > 12.0):
                self.state = 5
                self.state_start_time = current_time
                self.get_logger().info(
                    f"Turned into return lane at ({self.odom_x:.2f}, {self.odom_y:.2f}), yaw={math.degrees(self.odom_yaw):.1f} deg!"
                )
            else:
                twist.linear.x = 0.0
                twist.angular.z = float(np.clip(1.4 * yaw_err, -0.60, 0.60))
                if abs(twist.angular.z) < 0.35:
                    twist.angular.z = math.copysign(0.35, yaw_err)

        elif self.state == 5:  # SEEK_LANE
            yaw_err = normalize_angle(self.target_yaw - self.odom_yaw)
            twist.linear.x = self.forward_speed
            twist.angular.z = float(np.clip(self.kp_yaw * yaw_err, -0.3, 0.3))
            if (current_time - self.state_start_time > 0.3) and (left_detected or right_detected):
                self.state = 0
                self.no_row_frames = 0
                self.turn_dir *= -1.0  # Alternate turn direction at opposite headland
                self.get_logger().info(f"Return lane locked at y={self.odom_y:.2f}! Resuming LANE_FOLLOW.")

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = RowNavigator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
