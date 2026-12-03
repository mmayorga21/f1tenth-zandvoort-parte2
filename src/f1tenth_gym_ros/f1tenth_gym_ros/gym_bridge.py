# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""ROS bridge with one independent command/sensor binding per vehicle."""
from datetime import datetime, timezone
from pathlib import Path
import hashlib
import json

import gym
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.exceptions import ParameterUninitializedException
from rclpy.clock import Clock as TimerClock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, SetBool
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TransformStamped
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import TransformBroadcaster
from transforms3d import euler

from .simulation_session import SimulationSession
from .dual_control import MultiControlGate, finish_speed_limit
from .vehicle_configuration import vehicle_specs


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')
        defaults = {
            'ego_namespace': '', 'ego_odom_topic': '', 'ego_opp_odom_topic': '',
            'ego_scan_topic': '', 'ego_drive_topic': '', 'opp_namespace': '',
            'opp_odom_topic': '', 'opp_ego_odom_topic': '', 'opp_scan_topic': '',
            'opp_drive_topic': '', 'scan_distance_to_base_link': 0.0,
            'scan_fov': 0.0, 'scan_beams': 0, 'map_path': '', 'map_img_ext': '',
            'num_agent': 0, 'sx': 0.0, 'sy': 0.0, 'stheta': 0.0,
            'sx1': 0.0, 'sy1': 0.0, 'stheta1': 0.0, 'kb_teleop': False,
            'event_log_path': '~/.ros/f1tenth_zandvoort/events.jsonl',
            'drive_timeout_s': 0.3, 'opponent_start_offset_m': 0.0,
            'target_laps': 10, 'stopping_deceleration_mps2': 6.0,
            'synchronize_commands': False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.declare_parameter('vehicle_ids', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('vehicle_start_poses', Parameter.Type.DOUBLE_ARRAY)
        parameters = {name: self.get_parameter(name).value for name in defaults}
        for name in ('vehicle_ids', 'vehicle_start_poses'):
            try:
                parameters[name] = self.get_parameter(name).value
            except ParameterUninitializedException:
                parameters[name] = []
        self.specs = vehicle_specs(parameters)
        self.names = tuple(v.name for v in self.specs)
        self.multi = len(self.specs) > 1
        self.synchronize_commands = bool(parameters['synchronize_commands']) and self.multi
        self.last_ready_sensor_time = -np.inf
        self.start_poses = [list(v.start) for v in self.specs]
        self.drive_timeout_s = float(parameters['drive_timeout_s'])
        self.target_laps = parameters['target_laps']
        self.stopping_deceleration = float(parameters['stopping_deceleration_mps2'])
        if (not np.isfinite(self.drive_timeout_s) or self.drive_timeout_s <= 0
                or type(self.target_laps) is not int or self.target_laps < 1
                or not np.isfinite(self.stopping_deceleration) or self.stopping_deceleration <= 0):
            raise ValueError('Timeout, lap target and stopping deceleration must be positive')
        self.angle_min = -parameters['scan_fov']/2.0
        self.angle_max = parameters['scan_fov']/2.0
        self.angle_inc = parameters['scan_fov']/parameters['scan_beams']
        self.scan_distance_to_base_link = parameters['scan_distance_to_base_link']
        self.env = gym.make('f110_gym:f110-v0', map=parameters['map_path'],
                            map_ext=parameters['map_img_ext'], num_agents=len(self.specs))
        self.obs, _, self.done, _ = self.env.reset(np.array(self.start_poses))
        self.steady_clock = TimerClock(clock_type=ClockType.STEADY_TIME)
        self.session = SimulationSession(float(self.env.unwrapped.timestep))
        self.gate = MultiControlGate(self.names, self.drive_timeout_s) if self.multi else None
        if self.gate:
            self.gate.reset((self.session.run_id, self.session.session_id))
        self.commands = {v: [0.0, 0.0] for v in self.names}  # steering, speed
        self.drive_received = dict.fromkeys(self.names, None)
        self.controller_metadata = dict.fromkeys(self.names, None)
        self.lap_statuses, self.lap_status_received = {}, {}
        self.manual_stop_requested = False
        self.last_sensor_time_ns = None
        self.states = {}
        self._update_sim_state()
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.clock_pub = self.create_publisher(
            Clock, '/clock', QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.status_pub = self.create_publisher(String, '/sim/status', retained)
        self.event_pub = self.create_publisher(String, '/sim/events', 100)
        self.vehicle_status_pubs, self.collision_pubs = {}, {}
        self.scan_pubs, self.odom_pubs, self.drive_subs = {}, {}, {}
        self.vehicle_subscriptions = []
        for spec in self.specs:
            v = spec.name
            self.scan_pubs[v] = self.create_publisher(LaserScan, spec.scan_topic, 10)
            self.odom_pubs[v] = self.create_publisher(Odometry, spec.odom_topic, 10)
            self.collision_pubs[v] = self.create_publisher(Bool, f'/{v}/collision', retained)
            if self.multi:
                self.vehicle_status_pubs[v] = self.create_publisher(String, f'/{v}/sim/status', retained)
            prefix = f'/{v}' if self.multi else ''
            self.vehicle_subscriptions.extend([
                self.create_subscription(String, prefix+'/controller/status',
                    lambda msg, vehicle=v: self.controller_status_callback(msg, vehicle), retained),
                self.create_subscription(String, prefix+'/laps/status',
                    lambda msg, vehicle=v: self.laps_status_callback(msg, vehicle), retained)])
            self.drive_subs[v] = self.create_subscription(AckermannDriveStamped, spec.drive_topic,
                lambda msg, vehicle=v: self.drive_callback(msg, vehicle), 10)
        # Preserve the original cross-odometry topics for the two-vehicle mode.
        self.cross_odom_pubs = {}
        if len(self.specs) == 2 and not parameters['vehicle_ids']:
            for owner, other, key in [(self.names[0], self.names[1], 'ego_opp_odom_topic'),
                                      (self.names[1], self.names[0], 'opp_ego_odom_topic')]:
                self.cross_odom_pubs[other] = self.create_publisher(
                    Odometry, '/'+owner+'/'+parameters[key], 10)
        self.vehicle_subscriptions.append(self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.ego_reset_callback, 10))
        if self.multi:
            self.vehicle_subscriptions.append(self.create_subscription(
                PoseStamped, '/goal_pose', self.opp_reset_callback, 10))
        if parameters['kb_teleop']:
            self.vehicle_subscriptions.append(self.create_subscription(Twist, '/cmd_vel', self.teleop_callback, 10))
        self.static_map = None
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', retained)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map_source', self.map_callback, retained)
        log_path = Path(parameters['event_log_path']).expanduser()
        log_path.parent.mkdir(parents=True, exist_ok=True)
        self.event_log = log_path.open('a', buffering=1)
        self.configuration = {
            'map_path': parameters['map_path'], 'map_img_ext': parameters['map_img_ext'],
            'map_yaml_sha256': hashlib.sha256(Path(parameters['map_path']+'.yaml').read_bytes()).hexdigest(),
            'map_image_sha256': hashlib.sha256(Path(parameters['map_path']+parameters['map_img_ext']).read_bytes()).hexdigest(),
            'timestep_s': self.session.timestep, 'drive_timeout_s': self.drive_timeout_s,
            'vehicle_parameters': self.env.unwrapped.params, 'num_agents': len(self.specs),
            'vehicle_ids': list(self.names), 'starting_poses': self.start_poses,
            'opponent_start_offset_m': parameters['opponent_start_offset_m'],
            'completion_policy': 'all_vehicles_target_laps' if self.multi else 'target_laps',
            'target_laps': self.target_laps,
            'synchronize_commands': self.synchronize_commands,
            'stopping_deceleration_mps2': self.stopping_deceleration,
            'primary_finish_policy': 'stop_at_own_finish_gate' if self.multi else 'session_completion',
            'code_sha256': hashlib.sha256(b''.join(Path(__file__).with_name(n).read_bytes() for n in
                ('gym_bridge.py', 'simulation_session.py', 'dual_control.py', 'vehicle_configuration.py'))).hexdigest(),
        }
        self.reset_service = self.create_service(Trigger, '/sim/reset', self.reset_callback)
        self.pause_service = self.create_service(SetBool, '/sim/pause', self.pause_callback)
        self.end_service = self.create_service(Trigger, '/sim/end_attempt', self.end_callback)
        self.br = TransformBroadcaster(self)
        self.map_timer = self.create_timer(2.0, self.publish_map, clock=self.steady_clock)
        self.drive_timer = self.create_timer(self.session.timestep, self.drive_timer_callback, clock=self.steady_clock)
        self.sensor_timer = self.create_timer(0.004, self.timer_callback, clock=self.steady_clock)
        self.status_timer = self.create_timer(0.1, self.publish_status, clock=self.steady_clock)
        if any(s['vehicle_collision'] for s in self.states.values()):
            self.session.mark_collision()
        self.publish_status()

    def now(self):
        return self.steady_clock.now().nanoseconds/1e9

    def abort(self, reason):
        self.clear_commands()
        self.session.abort(reason)
        self.publish_status()

    def drive_callback(self, msg, vehicle):
        if not self.session.can_step or (self.session.completion_requested and not self.multi):
            return
        if self.multi and msg.header.frame_id != vehicle+'/base_link':
            self.abort(vehicle+'_command_frame_mismatch')
            return
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if self.synchronize_commands and stamp != self.session.time_ns:
            return
        if not np.isfinite([msg.drive.speed, msg.drive.steering_angle]).all():
            if self.multi:
                self.abort(vehicle+'_invalid_command')
            else:
                self.commands[vehicle] = [0.0, 0.0]
            return
        self.commands[vehicle] = [msg.drive.steering_angle, msg.drive.speed]
        self.drive_received[vehicle] = self.now()
        if self.gate:
            self.gate.on_drive(vehicle, self.now(), stamp)
        elif abs(msg.drive.speed) > 0:
            self.session.start()

    def clear_commands(self):
        for v in self.names:
            self.commands[v] = [0.0, 0.0]
            self.drive_received[v] = None

    def reset_environment(self, poses, reason):
        self.clear_commands()
        self.session.abort(reason)
        self.flush_events()
        self.obs, _, self.done, _ = self.env.reset(np.asarray(poses))
        self.session.reset(reason)
        self.manual_stop_requested = False
        self.lap_statuses.clear()
        self.lap_status_received.clear()
        if self.gate:
            self.gate.reset((self.session.run_id, self.session.session_id))
        self._update_sim_state()
        if any(s['vehicle_collision'] for s in self.states.values()):
            self.session.mark_collision()
        self.last_sensor_time_ns = None
        self.last_ready_sensor_time = -np.inf
        self.publish_status()
        self.timer_callback()

    def reset_callback(self, request, response):
        self.reset_environment(self.start_poses, 'reset_service')
        response.success = not self.session.collision
        response.message = self.session.session_id
        return response

    def reset_vehicle_pose(self, vehicle, pose, reason):
        q = pose.orientation
        yaw = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')[2]
        poses = [list(self.states[v]['pose']) for v in self.names]
        poses[self.names.index(vehicle)] = [pose.position.x, pose.position.y, yaw]
        self.reset_environment(poses, reason)

    def ego_reset_callback(self, msg):
        self.reset_vehicle_pose(self.names[0], msg.pose.pose, 'initialpose')

    def opp_reset_callback(self, msg):
        self.reset_vehicle_pose(self.names[1], msg.pose, 'goal_pose')

    def teleop_callback(self, msg):
        if self.multi or not self.session.can_step or self.session.completion_requested:
            return
        v = self.names[0]
        steering = 0.3 if msg.angular.z > 0 else (-0.3 if msg.angular.z < 0 else 0.0)
        self.commands[v] = [steering, msg.linear.x]
        self.drive_received[v] = self.now()
        if abs(msg.linear.x) > 0:
            self.session.start()

    def pause_callback(self, request, response):
        self.clear_commands()
        self.session.pause(request.data)
        self.publish_status()
        response.success, response.message = True, 'paused' if request.data else 'resumed with zero commands'
        return response

    def end_callback(self, request, response):
        if self.multi and self.session.state == 'running':
            self.manual_stop_requested = True
            response.success, response.message = True, 'Braking all vehicles before ending the attempt'
        else:
            self.clear_commands()
            response.success = self.session.end()
            response.message = 'attempt ended' if response.success else 'no running attempt'
        self.publish_status()
        return response

    def controller_status_callback(self, msg, vehicle):
        try:
            data = json.loads(msg.data)
            metadata = {k: data[k] for k in ('configuration', 'code_sha256', 'config_sha256')}
            if metadata != self.controller_metadata[vehicle]:
                self.controller_metadata[vehicle] = metadata
                self.session.emit('controller_configured')
            if self.gate:
                self.gate.on_controller(vehicle, data, self.now())
        except (ValueError, TypeError, KeyError):
            self.get_logger().warning('Ignoring invalid controller configuration metadata')

    def laps_status_callback(self, msg, vehicle):
        try:
            data = json.loads(msg.data)
            if self.multi:
                identity = self.session.snapshot()
                if all(data.get(k) == identity[k] for k in ('run_id', 'session_id', 'attempt_id')):
                    if data.get('vehicle_id') != vehicle:
                        self.abort(vehicle+'_lap_vehicle_mismatch')
                        return
                    self.lap_statuses[vehicle] = data
                    self.lap_status_received[vehicle] = self.now()
                    if self.session.state == 'running' and data.get('measurement_valid') is False:
                        self.abort(vehicle+'_lap_measurement_invalid')
                    elif self.session.request_joint_completion(self.lap_statuses, self.names, self.target_laps):
                        self.publish_status()
            elif self.session.request_completion(data):
                self.clear_commands()
                self.publish_status()
        except (ValueError, TypeError, AttributeError):
            self.get_logger().warning('Ignoring invalid lap completion status')

    def map_callback(self, msg):
        self.static_map = msg
        self.publish_map()

    def publish_map(self):
        if self.static_map is not None:
            self.map_pub.publish(self.static_map)

    def sim_stamp(self):
        stamp = Time()
        stamp.sec, stamp.nanosec = divmod(self.session.time_ns, 1_000_000_000)
        return stamp

    def vehicle_states(self):
        return {v: {**self.states[v], 'controller': self.controller_metadata[v]} for v in self.names}

    def publish_status(self):
        self.clock_pub.publish(Clock(clock=self.sim_stamp()))
        first = self.names[0]
        snapshot = {**self.session.snapshot(), 'pose': list(self.states[first]['pose']),
                    'velocity': list(self.states[first]['velocity']),
                    'configuration': self.configuration, 'controller': self.controller_metadata[first]}
        if self.multi:
            snapshot.update(stopping_requested=self.manual_stop_requested,
                controlled_stopping=(self.manual_stop_requested or self.session.completion_requested)
                                    and self.session.state == 'running',
                any_collision=self.session.collision,
                awaiting_joint_start=self.session.state == 'ready' and not self.gate.released,
                vehicles=self.vehicle_states())
            for v, publisher in self.vehicle_status_pubs.items():
                own = snapshot['vehicles'][v]
                status = {**snapshot, **own, 'vehicle_id': v,
                          'own_target_reached': self.lap_statuses.get(v, {}).get('target_reached') is True,
                          'braking_speed_limit_mps': self.braking_limit(own['velocity'][0])}
                publisher.publish(String(data=json.dumps(status)))
        self.status_pub.publish(String(data=json.dumps(snapshot)))
        for v in self.names:
            self.collision_pubs[v].publish(Bool(data=self.states[v]['vehicle_collision']))
        self.flush_events()

    def flush_events(self, publish=True):
        for event in self.session.events:
            event.update(recorded_at_utc=datetime.now(timezone.utc).isoformat(),
                         configuration=self.configuration, pose=list(self.states[self.names[0]]['pose']),
                         controller=self.controller_metadata[self.names[0]])
            if self.multi:
                event['vehicles'] = self.vehicle_states()
            line = json.dumps(event)
            self.event_log.write(line+'\n')
            if publish:
                self.event_pub.publish(String(data=line))
        self.session.events.clear()

    def braking_limit(self, speed):
        return max(0.0, abs(speed)-self.stopping_deceleration*self.session.timestep)

    def drive_timer_callback(self):
        if self.multi and self.session.can_step:
            health = self.gate.health(self.now(),
                {v: self.count_publishers(self.drive_subs[v].topic_name) for v in self.names})
            if self.session.state == 'ready':
                released = self.gate.released
                self.gate.released = health is None
                if released != self.gate.released:
                    self.clear_commands()
                    self.last_sensor_time_ns = None
                    self.publish_status()
                if self.gate.released and all(self.commands[v][1] > 0 for v in self.names):
                    self.session.start()
            elif health:
                self.abort(health)
            if self.session.state == 'running' and self.session.snapshot()['elapsed_sim_s'] > 1.0:
                if any(self.now()-self.lap_status_received.get(v, -np.inf) > 1.0 for v in self.names):
                    self.abort('lap_status_timeout')
        if not self.multi and self.session.can_step:
            v = self.names[0]
            if (self.commands[v][1] != 0 and self.drive_received[v] is not None
                    and self.now()-self.drive_received[v] > self.drive_timeout_s):
                self.abort('drive_timeout')
        if not self.session.can_step:
            return
        if self.synchronize_commands:
            if self.session.state == 'ready':
                return
            if not self.gate.commands_ready(self.session.time_ns):
                return
        actions = [list(self.commands[v]) for v in self.names]
        if self.multi:
            for i, v in enumerate(self.names):
                # Preserve the established two-car policy; all four cars use
                # independent finish gates in the new mode.
                if i == 0 or len(self.names) > 2:
                    actions[i][1] = min(actions[i][1], finish_speed_limit(
                        self.states[v]['pose'], self.start_poses[i], self.lap_statuses.get(v, {}),
                        self.target_laps, self.stopping_deceleration))
                if self.manual_stop_requested or self.session.completion_requested:
                    actions[i][1] = min(actions[i][1], self.braking_limit(self.states[v]['velocity'][0]))
            if self.session.state == 'ready':
                actions = np.zeros((len(self.names), 2))
        self.obs, _, self.done, _ = self.env.step(np.asarray(actions))
        self._update_sim_state()
        self.session.step(collision=any(s['vehicle_collision'] for s in self.states.values()))
        maximum_speed = max(abs(s['velocity'][0]) for s in self.states.values())
        if self.multi and self.manual_stop_requested and self.session.state == 'running' and maximum_speed < 0.02:
            self.session.end('target_laps_completed' if self.session.completion_requested else 'manual_stop')
        self.session.finish_if_stopped(maximum_speed)
        if self.session.collision:
            self.clear_commands()
        self.clock_pub.publish(Clock(clock=self.sim_stamp()))
        if self.session.events:
            self.publish_status()

    def _update_sim_state(self):
        self.states = {v: {
            'pose': [float(self.obs[k][i]) for k in ('poses_x', 'poses_y', 'poses_theta')],
            'velocity': [float(self.obs[k][i]) for k in ('linear_vels_x', 'linear_vels_y', 'ang_vels_z')],
            'vehicle_collision': bool(self.obs['collisions'][i]),
        } for i, v in enumerate(self.names)}

    def timer_callback(self):
        if self.last_sensor_time_ns == self.session.time_ns:
            replay_ready = (self.synchronize_commands and self.session.state == 'ready'
                            and not self.gate.released and self.now()-self.last_ready_sensor_time >= .05)
            # A best-effort scan can be dropped. Retry the frozen frame while
            # waiting for its commands, without stepping physics or sensor RNG.
            replay_running = (self.synchronize_commands and self.session.state == 'running'
                              and not self.gate.commands_ready(self.session.time_ns)
                              and self.now()-self.last_ready_sensor_time >= .05)
            if not (replay_ready or replay_running):
                return
        self.last_ready_sensor_time = self.now()
        self.last_sensor_time_ns = self.session.time_ns
        ts = self.sim_stamp()
        for i, v in enumerate(self.names):
            state = self.states[v]
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = ts, v+'/laser'
            scan.angle_min, scan.angle_max, scan.angle_increment = self.angle_min, self.angle_max, self.angle_inc
            scan.range_min, scan.range_max = 0.0, 30.0
            scan.ranges = list(self.obs['scans'][i])
            self.scan_pubs[v].publish(scan)
            quat = euler.euler2quat(0.0, 0.0, state['pose'][2], axes='sxyz')
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id = ts, 'map'
            odom.child_frame_id = v+'/base_link'
            odom.pose.pose.position.x, odom.pose.pose.position.y = state['pose'][:2]
            rotation = odom.pose.pose.orientation
            rotation.w, rotation.x, rotation.y, rotation.z = map(float, quat)
            odom.twist.twist.linear.x, odom.twist.twist.linear.y = state['velocity'][:2]
            odom.twist.twist.angular.z = state['velocity'][2]
            self.odom_pubs[v].publish(odom)
            if v in self.cross_odom_pubs:
                self.cross_odom_pubs[v].publish(odom)
            body = TransformStamped()
            body.header.stamp, body.header.frame_id, body.child_frame_id = ts, 'map', v+'/base_link'
            body.transform.translation.x, body.transform.translation.y = state['pose'][:2]
            body.transform.rotation = rotation
            self.br.sendTransform(body)
            laser = TransformStamped()
            laser.header.stamp, laser.header.frame_id, laser.child_frame_id = ts, v+'/base_link', v+'/laser'
            laser.transform.translation.x = self.scan_distance_to_base_link
            laser.transform.rotation.w = 1.0
            self.br.sendTransform(laser)
            for side in ('left', 'right'):
                wheel = TransformStamped()
                wheel.header.stamp = ts
                wheel.header.frame_id, wheel.child_frame_id = v+'/front_'+side+'_hinge', v+'/front_'+side+'_wheel'
                wq = euler.euler2quat(0.0, 0.0, self.commands[v][0], axes='sxyz')
                wheel.transform.rotation.w, wheel.transform.rotation.x, wheel.transform.rotation.y, wheel.transform.rotation.z = map(float, wq)
                self.br.sendTransform(wheel)


def main(args=None):
    rclpy.init(args=args)
    bridge = GymBridge()
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.session.abort('shutdown')
        bridge.flush_events(publish=False)
        bridge.event_log.close()
        bridge.env.close()
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
