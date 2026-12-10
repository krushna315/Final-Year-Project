#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32
import tf2_ros
from rclpy.duration import Duration
import numpy as np
import math

def rotate_vector_by_quaternion(q, v):
    """
    Rotates a 3D vector v by a quaternion q (x, y, z, w).
    """
    qx, qy, qz, qw = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    
    rx = vx + qw * tx + (qy * tz - qz * ty)
    ry = vy + qw * ty + (qz * tx - qx * tz)
    rz = vz + qw * tz + (qx * ty - qy * tx)
    return [rx, ry, rz]

class SprayController(Node):
    def __init__(self):
        super().__init__('spray_controller')
        
        # Subscribers and Publishers
        self.weed_sub = self.create_subscription(
            PoseArray, '/detected_weeds', self.weed_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        
        self.trigger_pub = self.create_publisher(
            Int32, '/spray_trigger', 10)
            
        # TF Setup
        self.tf_buffer = tf2_ros.Buffer(node=self)
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)
        
        # Robot State Variables
        self.robot_vx = 0.0
        
        # Weed Database: List of dicts representing physical weeds
        # e.g., {'x': x, 'y': y, 'sprayed': False, 'id': id}
        self.weeds = []
        
        # Latency Projection Constants
        # Slide 4: Predictive spray timing compensates for perception latency and valve delay
        # We assume:
        # - Valve physical opening delay = 80 ms
        self.valve_delay = 0.080 # seconds
        self.boom_x_offset = -0.64 # meters from base_link origin (Rear spray boom)
        
        # Nozzle configuration
        # Spaced along the Y-axis at pitch = 150mm
        self.nozzle_y_positions = [0.225, 0.075, -0.075, -0.225]
        # Each nozzle covers ±0.15m — wide enough to catch any aisle weed
        self.nozzle_span = 0.15
        
        # Control Loop timer running at 50 Hz (20ms step)
        self.control_timer = self.create_timer(0.02, self.control_loop)
        
        self.get_logger().info("Spray Controller node initialized with Kinematic Latency Projection.")

    def odom_callback(self, msg):
        self.robot_vx = msg.twist.twist.linear.x

    def weed_callback(self, msg):
        # Update our weed database with newly received weed poses
        for pose in msg.poses:
            wx = pose.position.x
            wy = pose.position.y
            
            # Check if this weed is already in our database (45cm distance matching)
            is_duplicate = False
            for w in self.weeds:
                dist = np.hypot(wx - w['x'], wy - w['y'])
                if dist < 0.45:
                    is_duplicate = True
                    break
                    
            if not is_duplicate:
                new_id = len(self.weeds)
                self.weeds.append({
                    'id': new_id,
                    'x': wx,
                    'y': wy,
                    'sprayed': False
                })
                self.get_logger().info(f"Registered weed {new_id} at ({wx:.2f}, {wy:.2f}) for tracking.")

    def control_loop(self):
        if not self.weeds:
            return
            
        try:
            # Lookup robot pose: transform from odom -> base_link gives robot position in odom
            trans = self.tf_buffer.lookup_transform(
                'odom', 'base_link', rclpy.time.Time())
            
            # Robot position and heading in odom frame
            robot_x = trans.transform.translation.x
            robot_y = trans.transform.translation.y
            q = trans.transform.rotation
            
            # Extract yaw from quaternion
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            robot_yaw = math.atan2(siny_cosp, cosy_cosp)
            cos_yaw = math.cos(robot_yaw)
            sin_yaw = math.sin(robot_yaw)
            
            # Dynamic spray trigger threshold: trigger slightly ahead of the boom
            # to compensate for valve delay
            x_trigger = self.boom_x_offset + self.robot_vx * self.valve_delay
            
            for w in self.weeds:
                if w['sprayed']:
                    continue
                    
                # Vector from robot to weed in odom frame
                dx_odom = w['x'] - robot_x
                dy_odom = w['y'] - robot_y
                
                # Rotate to robot (base_link) frame using robot heading
                # xr = forward component, yr = lateral component
                xr =  dx_odom * cos_yaw + dy_odom * sin_yaw
                yr = -dx_odom * sin_yaw + dy_odom * cos_yaw
                
                # Check if weed is within the spray trigger zone
                # (approaching from ahead: xr large positive, decreasing to trigger)
                # Trigger window: boom_offset - 0.5m < xr <= boom_offset + vx*delay
                if xr <= x_trigger and xr > (self.boom_x_offset - 0.5):
                    # Find the nozzle whose lateral coverage includes this weed
                    for idx, ny in enumerate(self.nozzle_y_positions):
                        if abs(yr - ny) <= self.nozzle_span:
                            w['sprayed'] = True
                            
                            # Publish nozzle trigger command
                            trigger_msg = Int32()
                            trigger_msg.data = idx
                            self.trigger_pub.publish(trigger_msg)
                            
                            # Log accuracy metrics
                            error_x = xr - self.boom_x_offset
                            error_y = yr - ny
                            self.get_logger().info(
                                f"[SPRAY TRIGGER] Nozzle {idx} fired! "
                                f"Weed ID: {w['id']} | Robot: ({robot_x:.2f},{robot_y:.2f}) | "
                                f"Weed: ({w['x']:.2f},{w['y']:.2f}) | "
                                f"Relative: ({xr:.3f},{yr:.3f}) | "
                                f"Lateral Error: {error_y*1000:.1f} mm | Speed: {self.robot_vx:.2f} m/s"
                            )
                            break
                            
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            # TF might not be ready yet
            pass

def main(args=None):
    rclpy.init(args=args)
    node = SprayController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
