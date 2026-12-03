"""Read-only, coloured half-circuit trails for the four-vehicle display."""
import json
import math

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .trajectory import Trajectory


class TrajectoryTrails(Node):
    def __init__(self):
        super().__init__('trajectory_trails')
        self.declare_parameter('vehicle_ids', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('colors', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('track_length_m', 388.0)
        self.declare_parameter('length_fraction', .5)
        self.names = tuple(self.get_parameter('vehicle_ids').value)
        flat = self.get_parameter('colors').value
        length = float(self.get_parameter('track_length_m').value)
        fraction = float(self.get_parameter('length_fraction').value)
        if (not self.names or len(set(self.names)) != len(self.names)
                or len(flat) != 3*len(self.names)
                or any(not math.isfinite(v) or not 0.0 <= v <= 1.0 for v in flat)
                or not math.isfinite(length) or length <= 0.0
                or not math.isfinite(fraction) or not 0.0 < fraction <= 1.0):
            raise ValueError('Invalid vehicle colours or trail length')
        self.colors = {v: tuple(flat[i*3:i*3+3]) for i, v in enumerate(self.names)}
        self.trails = {v: Trajectory(length*fraction) for v in self.names}
        self.last_stamps = dict.fromkeys(self.names, None)
        self.identity = None
        self.watermark = 0
        self.dirty = True
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(MarkerArray, '/vehicle_trails', retained)
        self.status_sub = self.create_subscription(String, '/sim/status', self.on_status, retained)
        self.odom_subs = [self.create_subscription(Odometry, '/'+v+'/odom',
                         lambda msg, name=v: self.on_pose(name, msg), 20) for v in self.names]
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.05, self.publish, clock=self.steady_clock)

    def on_status(self, msg):
        try:
            status = json.loads(msg.data)
            identity = (status['run_id'], status['session_id'])
            if (not all(isinstance(v, str) and v for v in identity)
                    or type(status['sim_time_ns']) is not int or status['sim_time_ns'] < 0):
                return
            if identity != self.identity:
                self.identity = identity
                self.dirty = True
                for v in self.names:
                    self.trails[v].clear()
                    self.last_stamps[v] = None
                clear = Marker(action=Marker.DELETEALL)
                clear.header.frame_id = 'map'
                self.publisher.publish(MarkerArray(markers=[clear]))
            self.watermark = status['sim_time_ns']
        except (ValueError, KeyError, TypeError):
            return

    def on_pose(self, vehicle, msg):
        if self.identity is None or msg.header.frame_id != 'map':
            return
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        previous = self.last_stamps[vehicle]
        if (stamp > self.watermark+250_000_000
                or (previous is not None and stamp <= previous)):
            return
        self.last_stamps[vehicle] = stamp
        point = msg.pose.pose.position
        previous_distance = self.trails[vehicle].distance
        self.trails[vehicle].add(point.x, point.y)
        if self.trails[vehicle].distance > previous_distance:
            self.dirty = True

    def publish(self):
        if not self.dirty:
            return
        markers = []
        stamp = self.get_clock().now().to_msg()
        for v in self.names:
            bands = {index: (alpha, points) for index, alpha, points in self.trails[v].bands()}
            for index in range(16):
                marker = Marker()
                marker.header.frame_id, marker.header.stamp = 'map', stamp
                marker.ns, marker.id = v, index
                marker.type = Marker.LINE_STRIP
                marker.pose.orientation.w = 1.0
                if index not in bands:
                    marker.action = Marker.DELETE
                else:
                    alpha, points = bands[index]
                    marker.action = Marker.ADD
                    marker.scale.x = .06
                    marker.color.r, marker.color.g, marker.color.b = self.colors[v]
                    marker.color.a = alpha
                    marker.points = [Point(x=float(x), y=float(y), z=.03) for x, y in points]
                markers.append(marker)
        self.publisher.publish(MarkerArray(markers=markers))
        self.dirty = False


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryTrails()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
