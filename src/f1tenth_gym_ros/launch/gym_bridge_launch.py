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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from f1tenth_gym_ros.vehicle_configuration import formation_parameters, vehicle_specs
import os
import yaml
import xacro

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('f1tenth_gym_ros'),
        'config',
        'sim.yaml'
        )
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=config,
                              description='Simulator parameter YAML'),
        DeclareLaunchArgument(
            'map_path', default_value='',
            description='Map path without extension; empty uses the simulator configuration'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('scenario_file', default_value='',
                             description='Optional multi-vehicle scenario definition'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(
            get_package_share_directory('f1tenth_gym_ros'), 'launch', 'gym_bridge.rviz')),
        OpaqueFunction(function=launch_nodes),
    ])


def launch_nodes(context):
    ld = LaunchDescription()
    config = LaunchConfiguration('config_file').perform(context)
    with open(config) as stream:
        config_dict = yaml.safe_load(stream)
    parameters = config_dict['bridge']['ros__parameters'].copy()
    scenario_file = LaunchConfiguration('scenario_file').perform(context)
    scenario = None
    if scenario_file:
        with open(scenario_file) as stream:
            scenario = yaml.safe_load(stream)
        parameters.update(formation_parameters(scenario))
        parameters['synchronize_commands'] = scenario['controller'].get('synchronize_commands', False)
        parameters['event_log_path'] = '~/.ros/f1tenth_zandvoort/four_vehicle_events.jsonl'
    selected_map = (LaunchConfiguration('map_path').perform(context)
                    or config_dict['bridge']['ros__parameters']['map_path'])
    selected_map = os.path.expanduser(selected_map)
    if not os.path.isabs(selected_map):
        selected_map = os.path.join(get_package_share_directory('f1tenth_gym_ros'), 'maps', selected_map)
    map_path = os.path.abspath(selected_map)
    extension = config_dict['bridge']['ros__parameters']['map_img_ext']
    for path in (map_path + '.yaml', map_path + extension):
        if not os.path.isfile(path):
            raise ValueError('Map file not found: ' + path)
    with open(map_path + '.yaml') as stream:
        map_metadata = yaml.safe_load(stream)
    declared_image = os.path.join(os.path.dirname(map_path), map_metadata['image'])
    if os.path.realpath(declared_image) != os.path.realpath(map_path + extension):
        raise ValueError('Map YAML image must match the image used by the physics backend')
    specs = vehicle_specs(parameters)

    bridge_node = Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge',
        name='bridge',
        parameters=[parameters, {'use_sim_time': False, 'map_path': map_path}]
    )
    rviz_node = Node(
        condition=IfCondition(LaunchConfiguration('rviz')),
        package='rviz2',
        executable='rviz2',
        name='rviz',
        parameters=[{'use_sim_time': True}],
        arguments=['-d', LaunchConfiguration('rviz_config')]
    )
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        remappings=[('map', 'map_source')],
        parameters=[{'yaml_filename': map_path + '.yaml'},
                    {'topic': 'map'},
                    {'frame_id': 'map'},
                    {'output': 'screen'},
                    {'use_sim_time': True}]
    )
    nav_lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{'use_sim_time': True},
                    {'autostart': True},
                    {'node_names': ['map_server']}]
    )
    # finalize
    ld.add_action(rviz_node)
    ld.add_action(bridge_node)
    ld.add_action(nav_lifecycle_node)
    ld.add_action(map_server_node)
    colors = {'blue': '0.3 0.57 1.0 1.0', 'orange': '1.0 0.57 0.1 1.0',
              'green': '0.2 0.85 0.3 1.0', 'purple': '0.65 0.3 0.9 1.0'}
    selected_colors = ([v['color'] for v in scenario['vehicles']] if scenario else
                       ['blue', 'orange', 'green', 'purple'][:len(specs)])
    model = os.path.join(get_package_share_directory('f1tenth_gym_ros'), 'launch', 'ego_racecar.xacro')
    for spec, color in zip(specs, selected_colors):
        prefix = spec.name.removesuffix('_racecar')
        description = xacro.process_file(model, mappings={
            'car_name': spec.name, 'body_rgba': colors[color]}).toxml()
        ld.add_action(Node(package='robot_state_publisher', executable='robot_state_publisher',
            name=prefix+'_robot_state_publisher',
            parameters=[{'use_sim_time': True, 'robot_description': description}],
            remappings=[('/robot_description', prefix+'_robot_description')]))

    return list(ld.entities)
