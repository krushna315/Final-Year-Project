#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.duration import Duration

class SprayVisualizer(Node):
    def __init__(self):
        super().__init__('spray_visualizer')
        
        self.trigger_sub = self.create_subscription(
            Int32, '/spray_trigger', self.trigger_callback, 10)
            
        self.marker_pub = self.create_publisher(
            MarkerArray, '/spray_markers', 10)
            
        self.spray_duration = 0.15 # 150ms spray pulse duration
        
        self.get_logger().info("Spray Visualizer node initialized.")

    def trigger_callback(self, msg):
        nozzle_idx = msg.data
        if nozzle_idx < 0 or nozzle_idx > 3:
            self.get_logger().error(f"Invalid nozzle index triggered: {nozzle_idx}")
            return
            
        # Create a marker representing the spray plume
        marker_arr = MarkerArray()
        
        marker = Marker()
        # The marker is attached to the respective nozzle frame
        marker.header.frame_id = f"nozzle_{nozzle_idx}"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "spray_plumes"
        marker.id = nozzle_idx
        
        # A cylinder or cone pointing downwards
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        
        # Position the cylinder slightly below the nozzle pointing down
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = -0.025 # Center of a 0.05m tall cylinder
        marker.pose.orientation.w = 1.0
        
        # Dimensions: 15cm spray width, 5cm height
        marker.scale.x = 0.15
        marker.scale.y = 0.15
        marker.scale.z = 0.05
        
        # Spray color: semi-transparent bright cyan-blue
        marker.color.r = 0.1
        marker.color.g = 0.6
        marker.color.b = 0.9
        marker.color.a = 0.6
        
        # Make the marker disappear after the spray duration
        marker.lifetime = Duration(seconds=self.spray_duration).to_msg()
        
        marker_arr.markers.append(marker)
        self.marker_pub.publish(marker_arr)

def main(args=None):
    rclpy.init(args=args)
    node = SprayVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
