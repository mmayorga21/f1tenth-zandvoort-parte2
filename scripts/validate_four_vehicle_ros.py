#!/usr/bin/env python3
"""Check four-car ROS integration; this does not certify ten laps or overtakes."""
import argparse
import itertools
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage

from map_footprint import MapFootprint, rectangles_overlap


VEHICLES = ('ego_racecar', 'opp_racecar', 'opp2_racecar', 'opp3_racecar')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--seconds', type=float, default=2.0)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('seconds must be positive')
    rclpy.init()
    node = Node('validate_four_vehicle_integration')
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          reliability=ReliabilityPolicy.RELIABLE)
    latest, scans, odom, descriptions, frames = {}, {}, {}, {}, set()
    checks, peak_speed = {}, dict.fromkeys(VEHICLES, 0.0)
    report = {'result': 'failed', 'mode': 'four_vehicle_integration_not_race_certification'}
    subscriptions = []

    def receive(key, msg):
        latest[key] = json.loads(msg.data)

    def on_odom(v, msg):
        odom[v] = msg
        peak_speed[v] = max(peak_speed[v], abs(msg.twist.twist.linear.x))

    for v in VEHICLES:
        for suffix in ('sim/status', 'controller/status', 'laps/status'):
            subscriptions.append(node.create_subscription(String, '/'+v+'/'+suffix,
                lambda msg, key=v+'/'+suffix: receive(key, msg), retained))
        subscriptions.extend([
            node.create_subscription(LaserScan, '/'+v+'/scan', lambda msg, car=v: scans.update({car: msg}), 10),
            node.create_subscription(Odometry, '/'+v+'/odom', lambda msg, car=v: on_odom(car, msg), 100),
            node.create_subscription(String, '/'+v.removesuffix('_racecar')+'_robot_description',
                lambda msg, car=v: descriptions.update({car: msg.data}), retained)])
    subscriptions.extend([
        node.create_subscription(String, '/sim/status', lambda msg: receive('sim', msg), retained),
        node.create_subscription(TFMessage, '/tf', lambda msg: frames.update(t.child_frame_id for t in msg.transforms), 100),
        node.create_subscription(TFMessage, '/tf_static', lambda msg: frames.update(t.child_frame_id for t in msg.transforms),
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))])
    clients = {v: node.create_client(SetBool, '/'+v+'/controller/enable') for v in VEHICLES}
    clients.update(reset=node.create_client(Trigger, '/sim/reset'), end=node.create_client(Trigger, '/sim/end_attempt'))

    def spin(seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)

    def wait(predicate, timeout=8.0):
        deadline = time.monotonic()+timeout
        while not predicate() and time.monotonic() < deadline:
            spin(.02)
        if not predicate():
            raise AssertionError('condition_timeout: '+str(latest.get('sim', {}).get('end_reason')))

    def call(name, enabled=None):
        assert clients[name].wait_for_service(timeout_sec=5), name
        req = Trigger.Request() if enabled is None else SetBool.Request(data=enabled)
        future = clients[name].call_async(req)
        wait(future.done)
        assert future.result().success, (name, future.result().message)
        spin(.12)

    def check(name, condition):
        assert condition, name
        checks[name] = True

    try:
        expected_frames = {v+suffix for v in VEHICLES
                           for suffix in ('/base_link', '/laser', '/front_left_wheel')}
        wait(lambda: len(latest) == 13 and len(scans) == len(odom) == len(descriptions) == 4
             and expected_frames <= frames, 35.0)
        source = latest['sim']
        check('four_vehicles_configured', source['configuration']['num_agents'] == 4
              and set(source['vehicles']) == set(VEHICLES))
        check('single_clock_and_status_publisher', all(node.count_publishers(t) == 1 for t in ('/clock', '/sim/status')))
        starts = source['configuration']['starting_poses']
        check('rectangle_dimensions', math.isclose(math.dist(starts[0][:2], starts[1][:2]), 5.0)
              and math.isclose(math.dist(starts[0][:2], starts[2][:2]), 1.0))
        length, width = (source['configuration']['vehicle_parameters'][k] for k in ('length', 'width'))
        body = MapFootprint(source['configuration']['map_path'], length, width)
        for v, start, scale in zip(VEHICLES, starts, (1.0, .5, .5, .5)):
            controller = latest[v+'/controller/status']
            config = controller['configuration']
            counter = latest[v+'/laps/status']['configuration']
            check(v+'_controller_binding', config['vehicle_id'] == v and config['speed_scale'] == scale
                  and config['max_speed_mps'] == 12.0 and not controller['armed'])
            check(v+'_counter_gate', math.isclose(counter['gate_x'], start[0])
                  and math.isclose(counter['gate_y'], start[1]))
            check(v+'_sensor_binding', scans[v].header.frame_id == v+'/laser'
                  and len(scans[v].ranges) == 1080 and odom[v].child_frame_id == v+'/base_link')
            check(v+'_publisher_binding', all(node.count_publishers('/'+v+'/'+topic) == 1
                                             for topic in ('scan', 'odom', 'drive')))
            check(v+'_clear_start', not body.collides(*start))
            links = {link.attrib['name'] for link in ET.fromstring(descriptions[v]).findall('link')}
            check(v+'_model_namespace', links and all(link.startswith(v+'/') for link in links))
            check(v+'_tf_frames', {v+'/base_link', v+'/laser', v+'/front_left_wheel'} <= frames)
        check('starting_bodies_do_not_overlap', all(not rectangles_overlap(starts[i], starts[j], length, width)
              for i, j in itertools.combinations(range(4), 2)))
        # Each row has one neighbour one metre away, inside both LiDAR FOVs.
        for v, bearing in zip(VEHICLES, (-math.pi/2, -math.pi/2, math.pi/2, math.pi/2)):
            scan = scans[v]
            index = round((bearing-scan.angle_min)/scan.angle_increment)
            distance = min(scan.ranges[index-3:index+4])
            check(v+'_sees_neighbour', .65 < distance < 1.0)
        call('reset')
        wait(lambda: latest['sim']['state'] == 'ready' and
             all(latest[v+'/laps/status']['state'] == 'ready' for v in VEHICLES))
        initial = [latest['sim']['vehicles'][v]['pose'] for v in VEHICLES]
        for v in VEHICLES[:-1]:
            call(v, True)
        spin(.5)
        check('three_controllers_cannot_start_four_cars', latest['sim']['state'] == 'ready'
              and latest['sim']['awaiting_joint_start'] and
              [latest['sim']['vehicles'][v]['pose'] for v in VEHICLES] == initial)
        call(VEHICLES[-1], True)
        wait(lambda: latest['sim']['state'] == 'running')
        spin(args.seconds)
        check('all_four_move_in_same_attempt', latest['sim']['state'] == 'running'
              and latest['sim']['attempt_valid'] is True and all(speed > .05 for speed in peak_speed.values())
              and all(latest[v+'/sim/status']['attempt_id'] == latest['sim']['attempt_id'] for v in VEHICLES))
        call('end')
        wait(lambda: latest['sim']['state'] == 'ended', 12.0)
        check('manual_stop_brakes_all_cars', latest['sim']['end_reason'] == 'manual_stop'
              and not latest['sim']['any_collision']
              and max(abs(s['velocity'][0]) for s in latest['sim']['vehicles'].values()) < .02)
        # The fourth controller must be supervised just as the original two are.
        call('reset')
        wait(lambda: latest['sim']['state'] == 'ready' and
             all(latest[v+'/laps/status']['state'] == 'ready' for v in VEHICLES))
        for v in VEHICLES:
            call(v, True)
        wait(lambda: latest['sim']['state'] == 'running')
        call(VEHICLES[-1], False)
        wait(lambda: latest['sim']['state'] == 'ended')
        check('fourth_controller_loss_invalidates_attempt', latest['sim']['attempt_valid'] is False
              and latest['sim']['end_reason'] == VEHICLES[-1]+'_controller_disabled')
        before = latest['sim']['sim_time_ns']
        spin(.3)
        check('invalid_attempt_freezes_physics', latest['sim']['sim_time_ns'] == before)
        report.update(result='passed', checks=checks, peak_speed_mps=peak_speed,
                      final_status=latest['sim'], ten_lap_validation=False)
    finally:
        for v in VEHICLES:
            try:
                call(v, False)
            except Exception:
                pass
        report.setdefault('checks', checks)
        output = Path(args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(report, indent=2)+'\n')
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({'result': report['result'], 'checks': len(checks), 'output': args.output}))


if __name__ == '__main__':
    main()
