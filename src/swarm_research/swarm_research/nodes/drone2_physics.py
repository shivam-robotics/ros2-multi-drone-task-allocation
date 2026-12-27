import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

class drone2_physics(Node):
    def __init__(self):
        super().__init__('drone2_physics')
        
        self.cmd_vel_subscriber = self.create_subscription(
            Twist,
            'drone2/cmd_vel',
            self.cmd_vel_callback,
            10
        )
        
        self.odometry_publisher = self.create_publisher(
            Odometry,
            'drone2/odometry',
            10
        )
        
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.linear_z = 0.0
        
        self.x = 25.0
        self.y = 0.0
        self.z = 0.5
        
        self.last_time = self.get_clock().now()

        self.timer = self.create_timer(0.1, self.timer_callback)

    def cmd_vel_callback(self, msg):
        self.linear_x = msg.linear.x
        self.linear_y = msg.linear.y
        self.linear_z = msg.linear.z

    def timer_callback(self):
        current_time = self.get_clock().now()

        dt = (current_time.nanoseconds - self.last_time.nanoseconds) / 1e9
        
        self.x += (self.linear_x * dt)
        self.y += (self.linear_y * dt)
        self.z += (self.linear_z * dt)
        
        odom_msg = Odometry()
        
        odom_msg.header.stamp = current_time.to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'drone2'
        
        odom_msg.pose.pose.position.x = float(self.x)
        odom_msg.pose.pose.position.y = float(self.y)
        odom_msg.pose.pose.position.z = float(self.z)
        
        self.odometry_publisher.publish(odom_msg)
        
        self.last_time = current_time

def main(args=None):
    rclpy.init(args=args)
    node = drone2_physics()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__=='__main__':
    main()