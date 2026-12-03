"""Vehicle bindings shared by the simulator and launch files."""
from dataclasses import dataclass
from pathlib import Path
import math
import re

from .dual_control import following_pose


def controller_parameters_for_map(scenario, map_path, base):
    """Apply the selected scenario map's tuning without changing the base."""
    parameters = dict(base)
    for settings in scenario.get('maps', {}).values():
        if Path(map_path).name == Path(settings['path_without_extension']).name:
            parameters.update(settings.get('controller_overrides', {}))
            break
    return parameters


@dataclass(frozen=True)
class VehicleSpec:
    name: str
    start: tuple
    scan_topic: str
    odom_topic: str
    drive_topic: str


def vehicle_specs(parameters):
    count = parameters['num_agent']
    if type(count) is not int or not 1 <= count <= 4:
        raise ValueError('num_agent must be an integer between one and four')
    names = parameters.get('vehicle_ids') or []
    flat = parameters.get('vehicle_start_poses') or []
    if names or flat:
        if len(names) != count or len(flat) != count*3:
            raise ValueError('Each vehicle requires an identifier and an x/y/yaw pose')
        poses = [tuple(flat[i:i+3]) for i in range(0, len(flat), 3)]
        topics = [(f'/{name}/scan', f'/{name}/odom', f'/{name}/drive') for name in names]
    else:
        if count > 2:
            raise ValueError('More than two vehicles require explicit identifiers and poses')
        names = [parameters['ego_namespace']]
        poses = [tuple(parameters[k] for k in ('sx', 'sy', 'stheta'))]
        topics = [(parameters['ego_scan_topic'],
                   names[0]+'/'+parameters['ego_odom_topic'], parameters['ego_drive_topic'])]
        if count == 2:
            names.append(parameters['opp_namespace'])
            offset = parameters.get('opponent_start_offset_m', 0.0)
            poses.append(tuple(following_pose(poses[0], offset)) if offset > 0 else
                         tuple(parameters[k] for k in ('sx1', 'sy1', 'stheta1')))
            topics.append((parameters['opp_scan_topic'],
                           names[1]+'/'+parameters['opp_odom_topic'], parameters['opp_drive_topic']))
    if (len(set(names)) != count or
            any(not isinstance(n, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', n)
                for n in names)):
        raise ValueError('Vehicle identifiers must be distinct ROS namespace names')
    if not all(math.isfinite(v) for pose in poses for v in pose):
        raise ValueError('Starting poses must be finite')
    return [VehicleSpec(name, pose, *topics[i]) for i, (name, pose) in enumerate(zip(names, poses))]


def formation_parameters(scenario):
    """Convert the agreed track-relative rectangle to ROS parameter arrays."""
    x, y, yaw = scenario['formation']['reference_pose']
    c, s = math.cos(yaw), math.sin(yaw)
    poses = []
    for vehicle in scenario['vehicles']:
        forward, left = (vehicle['start_offset_m'][k] for k in ('forward', 'left'))
        poses.extend([float(x+forward*c-left*s), float(y+forward*s+left*c), float(yaw)])
    result = {'num_agent': len(scenario['vehicles']),
              'vehicle_ids': [v['id'] for v in scenario['vehicles']],
              'vehicle_start_poses': poses,
              'target_laps': scenario['session']['target_laps_per_vehicle']}
    vehicle_specs(result)
    return result
