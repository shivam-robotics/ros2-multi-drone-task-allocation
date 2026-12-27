import json
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class CommSimulator(Node):
    """
    Passive communication-quality model.

    This node does NOT touch any real topic — it does not delay or drop
    droneX/heartbeat, droneX/odometry, etc. It independently runs a
    Gilbert-Elliott two-state Markov chain per drone and publishes the
    resulting link quality (state, packet-loss probability, latency) so
    data_logger.py can record it. You correlate this, after a run,
    against how the task allocation algorithm actually behaved
    (heartbeat gaps, reassignments captured in task_manager's events).

    Next step for later: wire this into an actual network shim once you
    move off local topics onto a real link. Not needed for proof-of-algorithm.
    """

    def __init__(self):
        super().__init__('comm_simulator')

        self.declare_parameter('good_to_bad_prob', 0.03)
        self.declare_parameter('bad_to_good_prob', 0.25)
        self.declare_parameter('good_packet_loss', 0.01)
        self.declare_parameter('bad_packet_loss', 0.35)
        self.declare_parameter('good_latency_ms', 8.0)
        self.declare_parameter('bad_latency_ms', 180.0)
        self.declare_parameter('tick_hz', 2.0)

        self.p_gb = self.get_parameter('good_to_bad_prob').value
        self.p_bg = self.get_parameter('bad_to_good_prob').value
        self.loss_good = self.get_parameter('good_packet_loss').value
        self.loss_bad = self.get_parameter('bad_packet_loss').value
        self.lat_good = self.get_parameter('good_latency_ms').value
        self.lat_bad = self.get_parameter('bad_latency_ms').value

        self.drone_ids = ['drone1', 'drone2']
        self.state = {d: 'GOOD' for d in self.drone_ids}
        self.status_pubs = {
            d: self.create_publisher(String, f'{d}/comm_status', 10)
            for d in self.drone_ids
        }

        tick_hz = self.get_parameter('tick_hz').value
        self.create_timer(1.0 / tick_hz, self.tick)

        self.get_logger().info(
            f'comm_simulator running (passive model) at {tick_hz} Hz for {self.drone_ids}'
        )

    def tick(self):
        for drone_id in self.drone_ids:
            self.step_markov(drone_id)
            self.publish_status(drone_id)

    def step_markov(self, drone_id):
        current = self.state[drone_id]
        if current == 'GOOD':
            if random.random() < self.p_gb:
                self.state[drone_id] = 'BAD'
        else:
            if random.random() < self.p_bg:
                self.state[drone_id] = 'GOOD'

    def publish_status(self, drone_id):
        state = self.state[drone_id]
        packet_loss = self.loss_good if state == 'GOOD' else self.loss_bad
        latency_ms = self.lat_good if state == 'GOOD' else self.lat_bad
        latency_ms += random.uniform(-0.15, 0.15) * latency_ms

        payload = {
            'drone_id': drone_id,
            'state': state,
            'packet_loss_prob': round(packet_loss, 4),
            'latency_ms': round(latency_ms, 2),
            'stamp': self.get_clock().now().nanoseconds * 1e-9,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pubs[drone_id].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CommSimulator()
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