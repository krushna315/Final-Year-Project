#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np
import time

class RowNavigator(Node):
    def __init__(self):
        super().__init__('row_navigator')
        
        # Publishers and Subscribers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)
            
        self.bridge = CvBridge()
        
        # Controller Parameters
        self.forward_speed = 0.25 # m/s
        self.kp = 0.0020 # Steering proportional gain
        
        # State Machine
        # 0: LANE_FOLLOW
        # 1: CLEARING_CROPS (drive straight past end of row)
        # 2: U_TURN (180 degree arc to next lane)
        # 3: SEEK_LANE (drive straight until rows seen)
        self.state = 0
        self.no_row_frames = 0
        self.state_start_time = 0.0
        
        self.enabled = True
        self.get_logger().info("Row Navigator: LANE_FOLLOW mode activated.")

    def image_callback(self, msg):
        if not self.enabled:
            return
            
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"CvBridge error: {e}")
            return
            
        h, w, _ = cv_image.shape
        cx = w / 2.0
        
        # Convert to HSV to segment crops
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        lower_green = np.array([30, 30, 30])
        upper_green = np.array([90, 255, 255])
        mask = cv2.inRange(hsv, lower_green, upper_green)
        
        # Use the full image to ensure we see plants further ahead
        roi = mask
        roi_h, roi_w = roi.shape
        roi_cx = roi_w / 2.0
        
        left_half = roi[:, 0:int(roi_cx)]
        right_half = roi[:, int(roi_cx):roi_w]
        
        M_left = cv2.moments(left_half)
        M_right = cv2.moments(right_half)
        
        u_left = roi_cx / 2.0
        u_right = roi_cx + (roi_cx / 2.0)
        
        left_detected = M_left['m00'] > 100
        right_detected = M_right['m00'] > 100
        
        if left_detected:
            u_left = M_left['m10'] / M_left['m00']
        if right_detected:
            u_right = (M_right['m10'] / M_right['m00']) + roi_cx
            
        # ─── STATE MACHINE ───────────────────────────────────────
        current_time = time.time()
        twist = Twist()
        
        if self.state == 0:  # LANE_FOLLOW
            if not left_detected and not right_detected:
                self.no_row_frames += 1
            else:
                self.no_row_frames = 0
                
            # If no rows seen for 75 consecutive frames (~5 secs), we reached the end of the lane
            if self.no_row_frames > 75:
                self.state = 1
                self.state_start_time = current_time
                self.get_logger().info("End of lane detected! Clearing crops...")
                
            else:
                # Normal visual servoing
                if left_detected and right_detected:
                    u_mid = (u_left + u_right) / 2.0
                    error = roi_cx - u_mid
                elif left_detected:
                    error = (u_left + 200.0) - roi_cx
                elif right_detected:
                    error = (u_right - 200.0) - roi_cx
                else:
                    error = 0.0
                    
                twist.linear.x = self.forward_speed
                steering = self.kp * error
                twist.angular.z = float(np.clip(steering, -0.6, 0.6))
                
        elif self.state == 1:  # CLEARING_CROPS
            # Drive straight for 2.5 seconds to fully clear the row
            twist.linear.x = self.forward_speed
            twist.angular.z = 0.0
            if current_time - self.state_start_time > 2.5:
                self.state = 2
                self.state_start_time = current_time
                self.get_logger().info("Starting U-Turn into second lane...")
                
        elif self.state == 2:  # U_TURN
            # Turn radius R = 0.65m (to shift exactly 1.3m into adjacent lane)
            # v = omega * R  =>  omega = v / R = 0.25 / 0.65 = 0.384 rad/s
            # Time to turn 180 degrees (pi rad) = pi / omega = 8.18 seconds
            # Turn left into the inner left aisle
            twist.linear.x = 0.25
            twist.angular.z = 0.384
            if current_time - self.state_start_time > 8.18:
                self.state = 3
                self.state_start_time = current_time
                self.get_logger().info("U-Turn complete. Seeking next lane...")
                
        elif self.state == 3:  # SEEK_LANE
            twist.linear.x = self.forward_speed
            twist.angular.z = 0.0
            # Wait at least 2 seconds before locking on, to avoid locking onto side weeds during turn exit
            if (current_time - self.state_start_time > 2.0) and (left_detected or right_detected):
                self.state = 0
                self.no_row_frames = 0
                self.get_logger().info("Rows detected! Resuming LANE_FOLLOW.")
                
        self.cmd_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = RowNavigator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
