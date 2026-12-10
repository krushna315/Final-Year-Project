#!/usr/bin/env python3

import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray, Pose
from visualization_msgs.msg import Marker, MarkerArray
from cv_bridge import CvBridge
import cv2
import numpy as np
import tf2_ros
from rclpy.duration import Duration

def rotate_vector_by_quaternion(q, v):
    """
    Rotates a 3D vector v by a quaternion q (x, y, z, w).
    Using the formula: v_rot = v + 2 * cross(q_xyz, cross(q_xyz, v) + q_w * v)
    """
    qx, qy, qz, qw = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    
    # 2 * cross(q_xyz, v)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    
    # v + qw * t + cross(q_xyz, t)
    rx = vx + qw * tx + (qy * tz - qz * ty)
    ry = vy + qw * ty + (qz * tx - qx * tz)
    rz = vz + qw * tz + (qx * ty - qy * tx)
    return [rx, ry, rz]

def yaw_from_quaternion(q):
    """
    Extracts yaw (heading) angle from a rotation quaternion q (x, y, z, w).
    """
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return np.arctan2(siny_cosp, cosy_cosp)

class WeedDetector(Node):
    def __init__(self):
        super().__init__('weed_detector')
        
        # ROS 2 Subscribers and Publishers
        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 1)
        self.info_sub = self.create_subscription(
            CameraInfo, '/camera/camera_info', self.info_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        
        self.image_pub = self.create_publisher(
            Image, '/camera/detections_image', 10)
        self.weed_pub = self.create_publisher(
            PoseArray, '/detected_weeds', 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/detected_weed_markers', 10)
        
        # TF Listener Setup (spin_thread=False keeps callbacks on main thread alongside cv2.imshow)
        self.tf_buffer = tf2_ros.Buffer(node=self)
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=False)
        
        self.bridge = CvBridge()
        
        # Camera Intrinsic Variables (will be updated by CameraInfo)
        self.fx = 467.73
        self.fy = 467.73
        self.cx = 320.0
        self.cy = 240.0
        self.camera_info_received = False
        
        # Robot speed tracking
        self.robot_vx = 0.0
        
        # Keep track of published weeds to assign unique marker IDs
        self.detected_weeds_in_world = []
        # Dedup radius: 45 cm (weeds in field have > 60 cm separation)
        self.weed_match_threshold = 0.45

        # Live OpenCV display window (enabled automatically when DISPLAY is available)
        self.declare_parameter('show_window', True)
        self.show_window = (
            bool(self.get_parameter('show_window').value)
            and bool(os.environ.get('DISPLAY'))
        )
        self.window_name = "AgroSpot - Weed Detection"
        self.latest_display_frame = None
        
        self.get_logger().info("Weed Detector node initialized.")

    def odom_callback(self, msg):
        self.robot_vx = msg.twist.twist.linear.x

    def info_callback(self, msg):
        # K is a 3x3 matrix in row-major order: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
        self.fx = msg.k[0]
        self.cx = msg.k[2]
        self.fy = msg.k[4]
        self.cy = msg.k[5]
        self.camera_info_received = True

    def image_callback(self, msg):
        try:
            # Convert ROS Image to OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"CvBridge conversion error: {e}")
            return
            
        # Get frame timestamp
        image_time = msg.header.stamp
        
        # Convert to HSV color space
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
        # Weeds: pure red (wraps around Hue 0 and 180) — high S excludes brown dirt and yellow fruits
        lower_red1 = np.array([0, 120, 30])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([170, 120, 30])
        upper_red2 = np.array([180, 255, 255])
        
        # Create weed mask
        mask_red1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask_red2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask_red = cv2.bitwise_or(mask_red1, mask_red2)
        mask_red = cv2.morphologyEx(mask_red, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))

        # Only detect weeds inside the current-lane trapezoidal ROI (excludes far/adjacent lanes)
        h_img, w_img = cv_image.shape[:2]
        roi_top_y = int(h_img * 0.52)
        roi_poly = np.array([
            [int(w_img * 0.27), h_img],        # bottom-left  (~173 px)
            [int(w_img * 0.42), roi_top_y],    # top-left     (~269 px)
            [int(w_img * 0.58), roi_top_y],    # top-right    (~371 px)
            [int(w_img * 0.73), h_img],        # bottom-right (~467 px)
        ], dtype=np.int32)
        roi_mask = np.zeros_like(mask_red)
        cv2.fillPoly(roi_mask, [roi_poly], 255)
        mask_red = cv2.bitwise_and(mask_red, roi_mask)

        # Draw subtle current-lane ROI guide on display frame
        cv2.polylines(cv_image, [roi_poly], isClosed=True, color=(255, 220, 0), thickness=1)
        
        # Find weed contours strictly within the current-lane ROI
        contours_weed, _ = cv2.findContours(mask_red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        # Output pose array for weeds
        detected_poses = PoseArray()
        detected_poses.header.stamp = image_time
        detected_poses.header.frame_id = 'odom'
        
        # Process & Draw Weeds only (red bounding boxes)
        weed_centers_px = []
        for c in contours_weed:
            area = cv2.contourArea(c)
            if area > 60:  # 60 px² minimum below horizon
                x, y, w, h = cv2.boundingRect(c)
                # Compute centroid
                M = cv2.moments(c)
                if M['m00'] > 0:
                    cx_px = M['m10'] / M['m00']
                    cy_px = M['m01'] / M['m00']
                    weed_centers_px.append((cx_px, cy_px))
                    
                    cv2.rectangle(cv_image, (x, y), (x+w, y+h), (0, 0, 255), 2)
                    cv2.putText(cv_image, "Weed", (x, max(15, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

        # 3. Project Weed Pixels to 3D World frame ('odom')
        if weed_centers_px:
            try:
                # Look up transform from 'odom' to the camera frame at the exact image capture time
                # 'camera_optical_link' is where the optical camera coordinates are defined
                dt = 0.0
                try:
                    trans = self.tf_buffer.lookup_transform(
                        'odom', 'camera_optical_link', image_time, timeout=Duration(seconds=0.15))
                except Exception as e:
                    # Fall back to latest available transform if exact timestamp is not yet in buffer
                    # We will compensate for the movement of the robot during this delay dt
                    trans = self.tf_buffer.lookup_transform(
                        'odom', 'camera_optical_link', rclpy.time.Time())
                    t_tf = rclpy.time.Time.from_msg(trans.header.stamp)
                    t_img = rclpy.time.Time.from_msg(image_time)
                    dt = (t_tf.nanoseconds - t_img.nanoseconds) / 1e9
                
                # Get camera translation and rotation relative to odom
                tx_odom = trans.transform.translation.x
                ty_odom = trans.transform.translation.y
                tz_odom = trans.transform.translation.z
                q_odom = trans.transform.rotation

                # Also lookup base_link pose for accurate lane-relative filtering
                base_trans = self.tf_buffer.lookup_transform(
                    'odom', 'base_link', rclpy.time.Time())
                bx = base_trans.transform.translation.x
                by = base_trans.transform.translation.y
                byaw = yaw_from_quaternion(base_trans.transform.rotation)
                cos_byaw = np.cos(byaw)
                sin_byaw = np.sin(byaw)
                
                for cx_px, cy_px in weed_centers_px:
                    # Ray in camera coordinates: [X_c, Y_c, Z_c] = [(u - cx) / fx, (v - cy) / fy, 1.0]
                    rx_c = (cx_px - self.cx) / self.fx
                    ry_c = (cy_px - self.cy) / self.fy
                    rz_c = 1.0
                    
                    # Transform ray vector to odom frame
                    rx_o, ry_o, rz_o = rotate_vector_by_quaternion(q_odom, [rx_c, ry_c, rz_c])
                    
                    # Intersect ray with weed visual centroid plane z_weed = 0.08 m
                    if rz_o < -1e-4:
                        lam = (0.08 - tz_odom) / rz_o
                        if lam > 0:
                            x_world = tx_odom + lam * rx_o
                            y_world = ty_odom + lam * ry_o
                            z_world = 0.0
                            
                            # Compensate for translation latency if fallback was used
                            if dt != 0.0:
                                dx = self.robot_vx * dt * cos_byaw
                                dy = self.robot_vx * dt * sin_byaw
                                x_world -= dx
                                y_world -= dy

                            # Robot-relative coordinates (works across all lanes after U-turns)
                            dx_r = x_world - bx
                            dy_r = y_world - by
                            x_rel = dx_r * cos_byaw + dy_r * sin_byaw
                            y_rel = -dx_r * sin_byaw + dy_r * cos_byaw
                            
                            # ---- Close-range aisle guard ----
                            # Only register weeds when aligned with a crop lane (not during 90-deg headland turn)
                            lane_aligned = abs(sin_byaw) < 0.35
                            in_field = lane_aligned and (0.4 < x_rel < 3.5) and (abs(y_rel) < 0.25)
                            
                            # Add to detection list if it represents a new physical weed
                            is_new = in_field
                            if in_field:
                                for prev_x, prev_y in self.detected_weeds_in_world:
                                    dist = np.hypot(x_world - prev_x, y_world - prev_y)
                                    if dist < self.weed_match_threshold:
                                        is_new = False
                                        break
                                    
                            if is_new:
                                self.detected_weeds_in_world.append((x_world, y_world))
                                self.get_logger().info(f"Detected NEW weed at x: {x_world:.3f}, y: {y_world:.3f} in world frame.")
                                
                                # Only publish truly NEW weed positions to spray controller
                                pose = Pose()
                                pose.position.x = x_world
                                pose.position.y = y_world
                                pose.position.z = z_world
                                detected_poses.poses.append(pose)
                            
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
                self.get_logger().warn(f"TF lookup failed: {e}", throttle_duration_sec=5.0)
        
        # Publish PoseArray of active detections (the spray controller needs this)
        self.weed_pub.publish(detected_poses)
        
        # Publish MarkerArray for RViz visualization
        self.publish_weed_markers(image_time)
        
        # HUD overlay and live OpenCV detection window
        cv2.putText(
            cv_image,
            f"Weeds: {len(weed_centers_px)} | Tracked: {len(self.detected_weeds_in_world)}",
            (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2
        )
        if self.show_window:
            self.latest_display_frame = cv_image.copy()
        
        # Publish processed image for RViz
        try:
            image_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
            image_msg.header = msg.header
            self.image_pub.publish(image_msg)
        except Exception as e:
            self.get_logger().error(f"Image message publish error: {e}")

    def publish_weed_markers(self, stamp):
        marker_array = MarkerArray()
        # Publish markers for all accumulated weeds
        for idx, (x, y) in enumerate(self.detected_weeds_in_world):
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = stamp
            marker.ns = 'weeds'
            marker.id = idx
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.05
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.06
            marker.scale.y = 0.06
            marker.scale.z = 0.1
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 0.8
            marker.lifetime = Duration(seconds=0.0).to_msg() # Persistent marker
            marker_array.markers.append(marker)
        
        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = WeedDetector()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.show_window and node.latest_display_frame is not None:
                try:
                    cv2.imshow(node.window_name, node.latest_display_frame)
                    cv2.waitKey(1)
                    node.latest_display_frame = None
                except cv2.error:
                    node.show_window = False
    except KeyboardInterrupt:
        pass
    finally:
        if node.show_window:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
