from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONDITIONS = {
    'baseline': {'good_to_bad_prob': 0.01, 'bad_to_good_prob': 0.5,
                 'good_packet_loss': 0.005, 'bad_packet_loss': 0.1,
                 'good_latency_ms': 5.0, 'bad_latency_ms': 40.0},
    'moderate': {'good_to_bad_prob': 0.03, 'bad_to_good_prob': 0.25,
                 'good_packet_loss': 0.01, 'bad_packet_loss': 0.35,
                 'good_latency_ms': 8.0, 'bad_latency_ms': 180.0},
    'severe':   {'good_to_bad_prob': 0.08, 'bad_to_good_prob': 0.15,
                 'good_packet_loss': 0.05, 'bad_packet_loss': 0.6,
                 'good_latency_ms': 15.0, 'bad_latency_ms': 400.0},
}
def launch_setup(context, *args, **kwargs):
    condition_name = LaunchConfiguration('condition').perform(context)
    battery1 = int(LaunchConfiguration('battery1').perform(context))
    battery2 = int(LaunchConfiguration('battery2').perform(context))
    single_drone = LaunchConfiguration('single_drone').perform(context) == 'true'
    comm_params = CONDITIONS.get(condition_name, CONDITIONS['baseline'])

    nodes = [
        Node(package='swarm_research', executable='task_manager', name='task_manager'),
        Node(package='swarm_research', executable='drone_controller1', name='drone_controller1',
             parameters=[{'initial_battery': battery1}]),
        Node(package='swarm_research', executable='drone1_physics', name='drone1_physics'),
        Node(package='swarm_research', executable='comm_simulator', name='comm_simulator', parameters=[comm_params]),
        Node(package='swarm_research', executable='data_logger', name='data_logger',
             parameters=[{'run_condition': condition_name}]),
    ]
    if not single_drone:
        nodes += [
            Node(package='swarm_research', executable='drone_controller2', name='drone_controller2',
                 parameters=[{'initial_battery': battery2}]),
            Node(package='swarm_research', executable='drone2_physics', name='drone2_physics'),
        ]
    return nodes

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('condition', default_value='baseline'),
        DeclareLaunchArgument('battery1', default_value='100'),
        DeclareLaunchArgument('battery2', default_value='100'),
        DeclareLaunchArgument('single_drone', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])