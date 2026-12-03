"""Launch the four-car formation with independent controllers and lap trackers."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from f1tenth_gym_ros.vehicle_configuration import (
    controller_parameters_for_map, formation_parameters, vehicle_specs)
import yaml


def generate_launch_description():
    share = get_package_share_directory('f1tenth_controller')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map_path', default_value='Zandvoort_map'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'obstacles.yaml')),
        OpaqueFunction(function=launch_nodes),
    ])


def launch_nodes(context):
    gym_share = get_package_share_directory('f1tenth_gym_ros')
    share = get_package_share_directory('f1tenth_controller')
    scenario_file = os.path.join(share, 'scenarios', 'four_vehicles.yaml')
    with open(scenario_file) as stream:
        scenario = yaml.safe_load(stream)
    parameters = formation_parameters(scenario)
    specs = vehicle_specs(parameters)
    with open(LaunchConfiguration('params_file').perform(context)) as stream:
        controller = yaml.safe_load(stream)['gap_follower']['ros__parameters']
    selected_map = LaunchConfiguration('map_path').perform(context)
    controller = controller_parameters_for_map(scenario, selected_map, controller)
    with open(os.path.join(share, 'config', 'lap_tracker.yaml')) as stream:
        laps = yaml.safe_load(stream)['lap_tracker']['ros__parameters']
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        gym_share, 'launch', 'gym_bridge_launch.py')), launch_arguments={
            'scenario_file': scenario_file,
            'map_path': selected_map,
            'rviz': LaunchConfiguration('rviz').perform(context),
            'rviz_config': os.path.join(gym_share, 'launch', 'four_vehicles.rviz')}.items())]
    for index, spec in enumerate(specs):
        vehicle = spec.name
        scale = scenario['controller']['primary_speed_scale' if index == 0 else 'secondary_speed_scale']
        actions.append(Node(package='f1tenth_controller', executable='gap_follower',
            name='gap_follower', namespace=vehicle, output='screen',
            parameters=[{**controller, 'vehicle_id': vehicle, 'speed_scale': scale,
                         'wait_for_clearance': scenario['controller'].get('wait_for_clearance', False),
                         'synchronize_commands': scenario['controller'].get('synchronize_commands', False)}],
            remappings=[('/scan', spec.scan_topic), ('/drive', spec.drive_topic),
                        ('/sim/status', '/'+vehicle+'/sim/status'),
                        ('/controller/status', '/'+vehicle+'/controller/status'),
                        ('/controller/enable', '/'+vehicle+'/controller/enable')]))
        actions.append(Node(package='f1tenth_controller', executable='lap_tracker',
            name='lap_tracker', namespace=vehicle, output='screen',
            parameters=[{**laps, 'vehicle_id': vehicle, 'display': False,
                         'target_laps': parameters['target_laps'], 'stop_counting_at_target': True,
                         'gate_x': spec.start[0], 'gate_y': spec.start[1], 'gate_yaw': spec.start[2],
                         'event_log_path': '~/.ros/f1tenth_zandvoort/'+vehicle+'_laps.jsonl'}],
            remappings=[('/ego_racecar/odom', spec.odom_topic),
                        ('/sim/status', '/'+vehicle+'/sim/status'),
                        ('/laps/status', '/'+vehicle+'/laps/status'),
                        ('/laps/events', '/'+vehicle+'/laps/events')]))
    rgb = {'blue': (.3, .57, 1.0), 'orange': (1.0, .57, .1),
           'green': (.2, .85, .3), 'purple': (.65, .3, .9)}
    visual = scenario['visualization']
    actions.append(Node(package='f1tenth_controller', executable='trajectory_trails',
        name='trajectory_trails', output='screen', parameters=[{
            'use_sim_time': True, 'vehicle_ids': parameters['vehicle_ids'],
            'colors': [value for vehicle in scenario['vehicles'] for value in rgb[vehicle['color']]],
            'track_length_m': visual['track_length_m'],
            'length_fraction': visual['trail_length_fraction']}]))
    return actions
