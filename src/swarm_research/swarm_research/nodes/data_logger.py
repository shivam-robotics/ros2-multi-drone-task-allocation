import csv
import json
import os
import time
from collections import defaultdict
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String
from nav_msgs.msg import Odometry
from my_robot_interfaces.msg import Heartbeat


class DataLogger(Node):
    """
    Central research data collector.

    Subscribes to every telemetry & event stream in the swarm (heartbeat,
    battery, odometry, comm_status from comm_simulator.py, and task_events
    from task_manager.py) and writes:
      - <log_dir>/telemetry_<run_id>.csv   -> sampled state, 2 Hz
      - <log_dir>/events_<run_id>.csv      -> discrete task events, as they happen
      - <result_dir>/summary_<run_id>.json -> aggregate stats, written on shutdown
    """

    def __init__(self):
        super().__init__('data_logger')

        default_data_root = os.path.join(os.getcwd(), 'src', 'swarm_research', 'data')
        self.declare_parameter('log_dir', os.path.join(default_data_root, 'log'))
        self.declare_parameter('result_dir', os.path.join(default_data_root, 'result'))
        self.declare_parameter('sample_hz', 2.0)

        self.log_dir = self.get_parameter('log_dir').value
        self.result_dir = self.get_parameter('result_dir').value
        os.makedirs(self.log_dir, exist_ok=True)
        os.makedirs(self.result_dir, exist_ok=True)

        self.declare_parameter('run_condition', 'unknown')
        condition = self.get_parameter('run_condition').value
        self.run_id = f"{condition}_{time.strftime('%Y%m%d_%H%M%S')}"
        self.telemetry_path = os.path.join(self.log_dir, f'telemetry_{self.run_id}.csv')
        self.events_path = os.path.join(self.log_dir, f'events_{self.run_id}.csv')
        self.summary_path = os.path.join(self.result_dir, f'summary_{self.run_id}.json')

        self.telemetry_file = open(self.telemetry_path, 'w', newline='')
        self.telemetry_writer = csv.writer(self.telemetry_file)
        self.telemetry_writer.writerow([
            'sim_time',
            'drone1_heartbeat', 'drone1_battery', 'drone1_x', 'drone1_y', 'drone1_z',
            'drone1_comm_state', 'drone1_packet_loss', 'drone1_latency_ms',
            'drone2_heartbeat', 'drone2_battery', 'drone2_x', 'drone2_y', 'drone2_z',
            'drone2_comm_state', 'drone2_packet_loss', 'drone2_latency_ms',
        ])

        self.events_file = open(self.events_path, 'w', newline='')
        self.events_writer = csv.writer(self.events_file)
        self.events_writer.writerow(['sim_time', 'event_type', 'drone_id', 'task_priority', 'detail'])
        self.state = defaultdict(lambda: None)

        for d in ('drone1', 'drone2'):
            self.create_subscription(Heartbeat, f'{d}/heartbeat', self._bind(self.on_heartbeat, d), 10)
            self.create_subscription(Int32, f'{d}/battery', self._bind(self.on_battery, d), 10)
            self.create_subscription(Odometry, f'{d}/odometry', self._bind(self.on_odom, d), 10)
            self.create_subscription(String, f'{d}/comm_status', self._bind(self.on_comm, d), 10)

        self.create_subscription(String, 'swarm/task_events', self.on_task_event, 10)

        self.stats = {
            'tasks_assigned': 0,
            'tasks_completed': 0,
            'tasks_failed': 0,
            'tasks_preempted': 0,
            'tasks_rejected': 0,
        }

        sample_hz = self.get_parameter('sample_hz').value
        self.create_timer(1.0 / sample_hz, self.sample_and_write)

        self.get_logger().info(f'data_logger started, run_id={self.run_id}')
        self.get_logger().info(f'telemetry -> {self.telemetry_path}')
        self.get_logger().info(f'events    -> {self.events_path}')

    @staticmethod
    def _bind(fn, drone_id):
        return lambda msg: fn(drone_id, msg)

    def on_heartbeat(self, drone_id, msg):
        self.state[f'{drone_id}_heartbeat'] = msg.timestamp

    def on_battery(self, drone_id, msg):
        self.state[f'{drone_id}_battery'] = msg.data

    def on_odom(self, drone_id, msg):
        self.state[f'{drone_id}_x'] = msg.pose.pose.position.x
        self.state[f'{drone_id}_y'] = msg.pose.pose.position.y
        self.state[f'{drone_id}_z'] = msg.pose.pose.position.z

    def on_comm(self, drone_id, msg):
        try:
            payload = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        self.state[f'{drone_id}_comm_state'] = payload.get('state')
        self.state[f'{drone_id}_packet_loss'] = payload.get('packet_loss_prob')
        self.state[f'{drone_id}_latency_ms'] = payload.get('latency_ms')

    def on_task_event(self, msg):
        try:
            payload = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return

        event_type = payload.get('event_type')
        sim_time = self.get_clock().now().nanoseconds * 1e-9
        self.events_writer.writerow([
            sim_time, event_type, payload.get('drone_id'),
            payload.get('task_priority'), payload.get('detail', ''),
        ])
        self.events_file.flush()

        key = {
            'ASSIGN_SENT': 'tasks_assigned',
            'COMPLETED': 'tasks_completed',
            'FAILED': 'tasks_failed',
            'PREEMPTED': 'tasks_preempted',
            'REJECTED': 'tasks_rejected',
        }.get(event_type)
        if key:
            self.stats[key] += 1

    def sample_and_write(self):
        sim_time = self.get_clock().now().nanoseconds * 1e-9
        row = [sim_time]
        for d in ('drone1', 'drone2'):
            row += [
                self.state[f'{d}_heartbeat'], self.state[f'{d}_battery'],
                self.state[f'{d}_x'], self.state[f'{d}_y'], self.state[f'{d}_z'],
                self.state[f'{d}_comm_state'], self.state[f'{d}_packet_loss'],
                self.state[f'{d}_latency_ms'],
            ]
        self.telemetry_writer.writerow(row)
        self.telemetry_file.flush()

    def write_summary(self):
        summary = dict(self.stats)
        summary['run_id'] = self.run_id
        summary['telemetry_file'] = self.telemetry_path
        summary['events_file'] = self.events_path
        with open(self.summary_path, 'w') as f:
            json.dump(summary, f, indent=2)
        self.get_logger().info(f'summary -> {self.summary_path}')

    def destroy_node(self):
        self.write_summary()
        self.telemetry_file.close()
        self.events_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DataLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()