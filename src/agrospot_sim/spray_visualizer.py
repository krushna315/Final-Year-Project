#!/usr/bin/env python3

import threading
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.duration import Duration
import tf2_ros

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.particle_emitter_pb2 import ParticleEmitter as GzParticleEmitter
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.boolean_pb2 import Boolean
    HAS_GZ = True
except Exception:
    HAS_GZ = False

# OdometryPublisher reports /odom directly in Gazebo world coordinates
SPAWN_OFFSET_X = 0.0
SPAWN_OFFSET_Y = 0.0


class SprayVisualizer(Node):
    def __init__(self):
        super().__init__('spray_visualizer')

        self.trigger_sub = self.create_subscription(
            Int32, '/spray_trigger', self.trigger_callback, 10)

        self.marker_pub = self.create_publisher(
            MarkerArray, '/spray_markers', 10)

        self.tf_buffer = tf2_ros.Buffer(node=self)
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)

        self.spray_duration = 1.4   # seconds (yellow spray particle burst visible in Gazebo/RViz)
        self.spot_duration = 12.0   # seconds (yellow sprayed marker stays on ground)
        self.marker_seq = 0
        self.gz_seq = 0
        self.stop_timers = {}

        # Gazebo transport node for particle emitters & 3D yellow spray droplet visuals
        self.gz_node = None
        self.gz_pubs = {}
        if HAS_GZ:
            try:
                self.gz_node = GzNode()
                for idx in range(4):
                    topic = f"/agrospot/spray_{idx}"
                    self.gz_pubs[idx] = self.gz_node.advertise(topic, GzParticleEmitter)
                self.get_logger().info("Gazebo yellow spray visual effects connected.")
            except Exception as e:
                self.get_logger().warn(f"Gazebo transport unavailable: {e}")
                self.gz_pubs = {}

        self.get_logger().info("Spray Visualizer node initialized.")

    def _set_gz_emitter(self, nozzle_idx, active):
        pub = self.gz_pubs.get(nozzle_idx)
        if pub is None:
            return
        msg = GzParticleEmitter()
        msg.name = f"spray_emitter_{nozzle_idx}"
        msg.emitting.data = bool(active)
        pub.publish(msg)

    def _spawn_gz_spray_effect(self, world_x, world_y, nozzle_z):
        if self.gz_node is None:
            return
        self.gz_seq += 1
        burst_name = f"spray_particles_{self.gz_seq}"
        spot_name = f"spray_spot_{self.gz_seq}"
        top_z = max(0.32, min(0.46, nozzle_z))

        # Cluster of bright yellow spray droplet spheres falling in a cone + ground ring
        droplet_offsets = [
            (0.00,  0.00, top_z * 0.85, 0.032),
            (0.03,  0.02, top_z * 0.68, 0.036),
            (-0.03, -0.02, top_z * 0.64, 0.036),
            (0.05, -0.04, top_z * 0.46, 0.040),
            (-0.05,  0.04, top_z * 0.42, 0.040),
            (0.00,  0.06, top_z * 0.30, 0.042),
            (0.06,  0.01, top_z * 0.24, 0.042),
            (-0.06, -0.04, top_z * 0.20, 0.045),
            (0.03, -0.07, 0.09,         0.045),
            (-0.02,  0.07, 0.08,        0.045),
        ]
        droplet_xml = []
        for i, (dx, dy, dz, r) in enumerate(droplet_offsets):
            droplet_xml.append(f"""      <visual name="drop_{i}">
        <pose>{dx:.3f} {dy:.3f} {dz:.3f} 0 0 0</pose>
        <geometry><sphere><radius>{r:.3f}</radius></sphere></geometry>
        <material>
          <ambient>1.0 0.92 0.0 1.0</ambient>
          <diffuse>1.0 0.92 0.0 1.0</diffuse>
          <emissive>0.95 0.82 0.0 1.0</emissive>
        </material>
      </visual>""")

        burst_sdf = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="{burst_name}"><static>true</static><pose>{world_x:.3f} {world_y:.3f} 0 0 0 0</pose>
    <link name="link">
{chr(10).join(droplet_xml)}
    </link>
  </model>
</sdf>"""

        spot_sdf = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="{spot_name}"><static>true</static><pose>{world_x:.3f} {world_y:.3f} 0 0 0 0</pose>
    <link name="link">
      <visual name="yellow_spot">
        <pose>0 0 0.012 0 0 0</pose>
        <geometry><cylinder><radius>0.14</radius><length>0.018</length></cylinder></geometry>
        <material>
          <ambient>1.0 0.90 0.0 1.0</ambient>
          <diffuse>1.0 0.90 0.0 1.0</diffuse>
          <emissive>0.85 0.75 0.0 1.0</emissive>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""

        def worker():
            try:
                req1 = EntityFactory()
                req1.sdf = burst_sdf
                ok1, resp1 = self.gz_node.request("/world/crop_field/create", req1, EntityFactory, Boolean, 1500)
                req2 = EntityFactory()
                req2.sdf = spot_sdf
                self.gz_node.request("/world/crop_field/create", req2, EntityFactory, Boolean, 1500)
                if not ok1 or not resp1.data:
                    self.get_logger().warn(f"Failed to spawn Gazebo spray visual {burst_name}")

                time.sleep(self.spray_duration)
                rem1 = Entity()
                rem1.name = burst_name
                rem1.type = Entity.MODEL
                self.gz_node.request("/world/crop_field/remove", rem1, Entity, Boolean, 1500)

                time.sleep(max(0.5, self.spot_duration - self.spray_duration))
                rem2 = Entity()
                rem2.name = spot_name
                rem2.type = Entity.MODEL
                self.gz_node.request("/world/crop_field/remove", rem2, Entity, Boolean, 1500)
            except Exception as e:
                self.get_logger().warn(f"Gazebo spray visual error: {e}")

        threading.Thread(target=worker, daemon=True).start()

    def trigger_callback(self, msg):
        nozzle_idx = msg.data
        if nozzle_idx < 0 or nozzle_idx > 3:
            self.get_logger().error(f"Invalid nozzle index triggered: {nozzle_idx}")
            return

        # 1. Trigger Gazebo particle emitter mist
        self._set_gz_emitter(nozzle_idx, True)
        if nozzle_idx in self.stop_timers:
            self.stop_timers[nozzle_idx].cancel()

        def stop_cb(idx=nozzle_idx):
            self._set_gz_emitter(idx, False)
            t = self.stop_timers.pop(idx, None)
            if t is not None:
                t.cancel()

        self.stop_timers[nozzle_idx] = self.create_timer(self.spray_duration, stop_cb)

        # 2. Lookup nozzle position for Gazebo yellow spray particles & RViz markers
        now_msg = self.get_clock().now().to_msg()
        marker_arr = MarkerArray()

        plume = Marker()
        plume.header.frame_id = f"nozzle_{nozzle_idx}"
        plume.header.stamp = now_msg
        plume.ns = "spray_plumes"
        plume.id = nozzle_idx
        plume.type = Marker.CYLINDER
        plume.action = Marker.ADD
        plume.pose.position.x = 0.0
        plume.pose.position.y = 0.0
        plume.pose.position.z = -0.22
        plume.pose.orientation.w = 1.0
        plume.scale.x = 0.18
        plume.scale.y = 0.18
        plume.scale.z = 0.44
        plume.color.r = 1.0
        plume.color.g = 0.90
        plume.color.b = 0.0
        plume.color.a = 0.85
        plume.lifetime = Duration(seconds=self.spray_duration).to_msg()
        marker_arr.markers.append(plume)

        try:
            trans = self.tf_buffer.lookup_transform(
                'odom', f'nozzle_{nozzle_idx}', rclpy.time.Time())
            ox = trans.transform.translation.x
            oy = trans.transform.translation.y
            oz = trans.transform.translation.z

            self._spawn_gz_spray_effect(ox + SPAWN_OFFSET_X, oy + SPAWN_OFFSET_Y, oz)

            spot = Marker()
            spot.header.frame_id = 'odom'
            spot.header.stamp = now_msg
            spot.ns = "spray_spots"
            spot.id = self.marker_seq
            self.marker_seq += 1
            spot.type = Marker.CYLINDER
            spot.action = Marker.ADD
            spot.pose.position.x = ox
            spot.pose.position.y = oy
            spot.pose.position.z = 0.012
            spot.pose.orientation.w = 1.0
            spot.scale.x = 0.24
            spot.scale.y = 0.24
            spot.scale.z = 0.02
            spot.color.r = 1.0
            spot.color.g = 0.90
            spot.color.b = 0.0
            spot.color.a = 0.80
            spot.lifetime = Duration(seconds=self.spot_duration).to_msg()
            marker_arr.markers.append(spot)
        except Exception as e:
            self.get_logger().warn(f"Spray TF lookup failed: {e}", throttle_duration_sec=3.0)

        self.marker_pub.publish(marker_arr)


def main(args=None):
    rclpy.init(args=args)
    node = SprayVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
