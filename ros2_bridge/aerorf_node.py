"""ROS 2 bridge node integrating AeroRF-Swarm with aerial-autonomy-stack (PX4/RViz2).

Run on Ubuntu 24.04 + ROS 2 Jazzy (or inside aerial-autonomy-stack Docker):
    python3 ros2_bridge/aerorf_node.py
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from aerorf.locator import solve_target_3d
from aerorf.tracker import MultiTargetTracker


def create_ros2_node():
    import rclpy
    from geometry_msgs.msg import Pose, PoseArray
    from rclpy.node import Node
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker, MarkerArray

    class AeroRfBridgeNode(Node):
        def __init__(self):
            super().__init__("aerorf_swarm_bridge")
            self.tracker = MultiTargetTracker()
            self.drones = {}
            self.sub_csi = self.create_subscription(String, "/aerorf/bistatic_ranges", self.on_ranges, 10)
            self.pub_poses = self.create_publisher(PoseArray, "/aerorf/targets_3d", 10)
            self.pub_markers = self.create_publisher(MarkerArray, "/aerorf/markers", 10)
            self.get_logger().info("AeroRF-Swarm ROS 2 bridge ready.")

        def on_ranges(self, msg):
            payload = json.loads(msg.data)
            drones = payload["drones"]
            meas = [(int(i), int(j), float(d)) for i, j, d in payload["measurements"]]
            solved = solve_target_3d(drones, meas)
            tracks = self.tracker.step([solved["estimated_xyz"]], dt=0.2)

            pa = PoseArray()
            pa.header.frame_id = "map"
            ma = MarkerArray()
            for idx, tr in enumerate(tracks):
                p = Pose()
                p.position.x, p.position.y, p.position.z = tr["pos"]
                pa.poses.append(p)

                mk = Marker()
                mk.header.frame_id = "map"
                mk.id = idx
                mk.type = Marker.SPHERE
                mk.action = Marker.ADD
                mk.pose = p
                diam = max(0.2, solved["uncertainty_radius_m"] * 2.0)
                mk.scale.x = mk.scale.y = mk.scale.z = diam
                mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.13, 0.83, 0.93, 0.45
                ma.markers.append(mk)

            self.pub_poses.publish(pa)
            self.pub_markers.publish(ma)

    return rclpy, AeroRfBridgeNode


if __name__ == "__main__":
    try:
        rclpy, NodeCls = create_ros2_node()
    except ImportError as exc:
        raise SystemExit(
            f"ROS 2 (rclpy) not installed in this environment: {exc}. "
            "Run inside ROS 2 Jazzy or aerial-autonomy-stack Docker."
        )
    rclpy.init()
    node = NodeCls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
