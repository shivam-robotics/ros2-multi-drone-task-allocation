import time
import rclpy
from rclpy.node import Node
import asyncio
from my_robot_interfaces.msg import Heartbeat

from std_msgs.msg import Int32,Empty
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from collections import defaultdict
from rclpy.action import ActionServer, GoalResponse, CancelResponse 
from my_robot_interfaces.action import TaskAssign
from my_robot_interfaces.action._task_assign import TaskAssign_Feedback
from rclpy.callback_groups import ReentrantCallbackGroup

from swarm_research.utils.task1_launcher import task1_launch
from swarm_research.utils.task2_launcher import task2_launch
from swarm_research.utils.task3_launcher import task3_launch

class Drone_controller1(Node):
    def __init__(self):
        super().__init__('drone_controller1')
        
        self.drone_id = "drone1"
        self.declare_parameter('initial_battery', 100)
        self.drone_battery = self.get_parameter('initial_battery').value
        self.drone1_data = defaultdict(dict)
        
        self.cx, self.cy, self.cz = 0.0, 0.0, 0.0

        self.heartbeat_publisher = self.create_publisher(Heartbeat, "drone1/heartbeat", 10)
        self.battery_health_pub = self.create_publisher(Int32, 'drone1/battery', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, 'drone1/cmd_vel', 10)
        
        self.odom_sub = self.create_subscription(
            Odometry, 'drone1/odometry', self.odom_callback, 10
        )
        self.is_dead = False
        self.kill_sub = self.create_subscription(Empty, 'drone1/inject_death', self.handle_kill_switch, 10)

        self.action_server = ActionServer(
            self,
            TaskAssign,
            'drone1/task_assignment',
            execute_callback=self.mission_execution_callback,
            goal_callback=self.handle_goal_validation,
            cancel_callback=self.cancel_request_callback,
            callback_group=ReentrantCallbackGroup()
        )
        
        self.timer_drone1 = self.create_timer(1.0, self.data_publisher)
        self.get_logger().info("Drone 1 Controller is fully operational.")

    def odom_callback(self, msg):
        self.cx = msg.pose.pose.position.x
        self.cy = msg.pose.pose.position.y
        self.cz = msg.pose.pose.position.z

    def data_publisher(self):
        if self.is_dead:
            return
        self.heartbeat_msg = Heartbeat()
        self.heartbeat_msg.drone_id = self.drone_id
        self.heartbeat_msg.timestamp = self.get_clock().now().nanoseconds * 1e-9
        self.heartbeat_publisher.publish(self.heartbeat_msg)
        self.drone1_data[self.drone_id]["heartbeat"] = self.heartbeat_msg.timestamp
        
        self.msg = Int32()
        self.msg.data = self.drone_battery
        self.battery_health_pub.publish(self.msg)
        self.drone1_data[self.drone_id]["battery"] = self.drone_battery

    def handle_goal_validation(self, goal_request):
        task_payload = goal_request.task_goal_payload
        energy_required = task_payload.task_params[3] 

        if self.drone_battery < energy_required:
            self.get_logger().warn(f"Goal REJECTED: Low battery ({self.drone_battery}% < {energy_required}%)")
            return GoalResponse.REJECT
            
        self.get_logger().info(f"Goal ACCEPTED for Task ID: {task_payload.task_id} ({task_payload.task_type})")
        return GoalResponse.ACCEPT

    def cancel_request_callback(self, goal_handle):
        self.get_logger().warn("Task Manager requested a cancellation. Stopping mission safely...")
        return CancelResponse.ACCEPT

    def mission_execution_callback(self, goal_handle):
        self.get_logger().info("Initializing Generator-driven mission loop...")
        
        task_msg = goal_handle.request.task_goal_payload
        
        base_coor = (self.cx, self.cy, self.cz)
        task_coord = tuple(float(c) for c in task_msg.task_coordinate)
        
        north_coord = tuple(float(c) for c in task_msg.north)
        east_coord  = tuple(float(c) for c in task_msg.east)
        south_coord = tuple(float(c) for c in task_msg.south)
        west_coord  = tuple(float(c) for c in task_msg.west)

        mission_generator = None
        
        if "Boundary_patrol" in task_msg.task_type:
            mission_generator = task3_launch(
                battery_health=self.drone_battery,
                get_current_pos=lambda: (self.cx, self.cy, self.cz),
                get_sim_time=lambda: self.get_clock().now().nanoseconds * 1e-9,
                base_coor=base_coor,
                north_coor=north_coord,
                east_coor=east_coord,
                south_coor=south_coord,
                west_coor=west_coord,
                task_params=list(task_msg.task_params)
            )
        elif "Area_capture" in task_msg.task_type:
            mission_generator = task2_launch(
                get_current_pos=lambda: (self.cx, self.cy, self.cz),
                get_current_time=lambda: self.get_clock().now().nanoseconds * 1e-9,
                battery_health=self.drone_battery,
                task_parameter=list(task_msg.task_params),
                chargin_coor=base_coor,
                center_coor=task_coord
            )
        else:
            mission_generator = task1_launch(
                battery_health=self.drone_battery,
                get_current_pos=lambda: (self.cx, self.cy, self.cz),
                get_sim_time=lambda: self.get_clock().now().nanoseconds * 1e-9,
                base_coor=base_coor,
                target_coor=task_coord,
                task_params=list(task_msg.task_params)
            )

        feedback_msg = TaskAssign.Feedback()
        from my_robot_interfaces.msg import TaskProgress
        
        last_valid_progress = 0
        last_valid_battery = self.drone_battery

        self.get_logger().info(f"🚀 Mission Loop Started for Task ID: {task_msg.task_id}!")

        for velocity_tuple, progress, updated_battery in mission_generator:
            if self.is_dead:
                            self.cmd_vel_pub.publish(Twist())
                            goal_handle.abort()
                            self.get_logger().error(f"💀 Task {task_msg.task_id} aborted — drone killed mid-flight!")
                            result = TaskAssign.Result()
                            result.task_result_payload.task_id = task_msg.task_id
                            result.task_result_payload.status = "DRONE_DEAD"
                            result.task_result_payload.progress = int(last_valid_progress)
                            return result
            


            if goal_handle.is_cancel_requested:
                self.cmd_vel_pub.publish(Twist()) 
                goal_handle.canceled()
                self.get_logger().error(f"🛑 Task {task_msg.task_id} was CANCELED!")
                
                result = TaskAssign.Result()
                result.task_result_payload.task_id = task_msg.task_id
                result.task_result_payload.status = "CANCELED"
                result.task_result_payload.progress = int(last_valid_progress)
                return result

            if velocity_tuple is not None:
                vx, vy, vz = velocity_tuple
                twist = Twist()
                twist.linear.x = float(vx)
                twist.linear.y = float(vy)
                twist.linear.z = float(vz)
                self.cmd_vel_pub.publish(twist)

            if progress is not None:
                if int(progress) == -1:
                    self.cmd_vel_pub.publish(Twist())
                    self.get_logger().error(f"⏰ Task {task_msg.task_id} TIMED OUT!")
                    goal_handle.abort()
                    result = TaskAssign.Result()
                    result.task_result_payload.task_id = task_msg.task_id
                    result.task_result_payload.status = "FAILED"
                    result.task_result_payload.progress = int(last_valid_progress)
                    return result
                if int(progress) != last_valid_progress:
                    self.get_logger().info(f"📈 Progress Update: {int(progress)}% | Battery: {last_valid_battery}%")
                last_valid_progress = int(progress)
            if updated_battery is not None:
                last_valid_battery = int(updated_battery)
                self.drone_battery = last_valid_battery

            progress_payload = TaskProgress()
            progress_payload.task_id = int(task_msg.task_id)
            progress_payload.status = "EXECUTING_GENERATOR"
            progress_payload.progress = int(last_valid_progress)
            
            feedback_msg.task_feedback_payload = progress_payload
            goal_handle.publish_feedback(feedback_msg)

           


            time.sleep(0.1)

        self.cmd_vel_pub.publish(Twist())
        goal_handle.succeed()
        self.get_logger().info(f"✅ Task {task_msg.task_id} has COMPLETED successfully!")

        result = TaskAssign.Result()
        result.task_result_payload.task_id = task_msg.task_id
        result.task_result_payload.status = "COMPLETED"
        result.task_result_payload.progress = 100
        return result

    def handle_kill_switch(self, msg):
        if not self.is_dead:
            self.get_logger().error("💀 Fault injected: drone1 marked DEAD by external trigger.")
            self.is_dead = True


def main(args=None):
    rclpy.init(args=args)
    node = Drone_controller1()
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

if __name__ == '__main__':
    main()
