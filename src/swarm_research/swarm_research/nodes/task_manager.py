import os
import rclpy
import json
from rclpy.node import Node
from rclpy.action import ActionClient
from my_robot_interfaces.msg import Heartbeat
from my_robot_interfaces.msg import TaskProgress
from std_msgs.msg import Int32 , String
from collections import defaultdict
from swarm_research.utils import task1, task2, task3
from my_robot_interfaces.action import TaskAssign

class task_manager(Node):
    def __init__(self):
        super().__init__('task_manager')
        
        self.drone_data = defaultdict(dict)
        
        self.t1 = task1.get_task1()
        self.t2 = task2.get_task2()
        self.t3 = task3.get_task3()
        self.MAX_RETRIES = 3

        self.task_data = defaultdict(dict)
        self.task_data[1] = {
            "task_name": self.t2.task_type,
            "task_update": "Unassigned",
            "battery_requirements": self.t2.task_params[3],
            "estimated_time": self.t2.task_params[2],
            "task_id": self.t2.task_id,
            "msg_payload": self.t2,
            "retry_count": 0
        }
        self.task_data[2] = {
            "task_name": self.t3.task_type,
            "task_update": "Unassigned",
            "battery_requirements": self.t3.task_params[3],
            "estimated_time": self.t3.task_params[2],
            "task_id": self.t3.task_id,
            "msg_payload": self.t3,
            "retry_count": 0
        }
        self.task_data[3] = {
            "task_name": self.t1.task_type,
            "task_update": "Unassigned",
            "battery_requirements": self.t1.task_params[3],
            "estimated_time": self.t1.task_params[2],
            "task_id": self.t1.task_id,
            "msg_payload": self.t1,
            "retry_count": 0
        }

        self.unassigned_queue = list(self.task_data.keys())
        
        self.minimum_estimated_battery = min(
            self.task_data[1]["battery_requirements"],
            self.task_data[2]["battery_requirements"],
            self.task_data[3]["battery_requirements"]
        )

        self.drone1_id = None
        self.drone2_id = None
        
        self.drone1_action_client = ActionClient(self, TaskAssign, 'drone1/task_assignment')
        self.drone2_action_client = ActionClient(self, TaskAssign, 'drone2/task_assignment')
        self.event_pub = self.create_publisher(String, 'swarm/task_events', 10)
        
        self.heartbeat_sub1 = self.create_subscription(Heartbeat, 'drone1/heartbeat', self.heartbeat_callback1, 10)
        self.heartbeat_sub2 = self.create_subscription(Heartbeat, 'drone2/heartbeat', self.heartbeat_callback2, 10)
        self.battery_sub1 = self.create_subscription(Int32, 'drone1/battery', self.battery_callback1, 10)
        self.battery_sub2 = self.create_subscription(Int32, 'drone2/battery', self.battery_callback2, 10)
        
        self.create_timer(1.0, self.callback)
        self.get_logger().info('Task Manager initialized and operating at 1Hz.')

    def init_drone_if_new(self, drone_id):
        """Initialize drone state when first heartbeat received"""
        if drone_id and "task_status" not in self.drone_data[drone_id]:
            self.drone_data[drone_id]["task_status"] = None
            self.drone_data[drone_id]["Availability"] = "Yes"
            self.drone_data[drone_id]["task_id"] = 0
            self.drone_data[drone_id]["task_prior_id"] = 0
            self.drone_data[drone_id]["battery"] = 100
            self.drone_data[drone_id]["status"] = "ALIVE"
            self.drone_data[drone_id]["goal_handle"] = None

    def heartbeat_callback1(self, msg):
        self.drone1_id = msg.drone_id
        self.init_drone_if_new(self.drone1_id)
        self.drone_data[self.drone1_id]["heartbeat"] = msg.timestamp

    def heartbeat_callback2(self, msg):
        self.drone2_id = msg.drone_id
        self.init_drone_if_new(self.drone2_id)
        self.drone_data[self.drone2_id]["heartbeat"] = msg.timestamp

    def battery_callback1(self, msg):
        if self.drone1_id:
            self.drone_data[self.drone1_id]["battery"] = msg.data

    def battery_callback2(self, msg):
        if self.drone2_id:
            self.drone_data[self.drone2_id]["battery"] = msg.data

    def callback(self):
        """Main task management loop (1 Hz)"""
        current_time = self.get_clock().now().nanoseconds * 1e-9

        for d_id in [self.drone1_id, self.drone2_id]:
            if not d_id or d_id not in self.drone_data:
                continue
                
            last_heartbeat = self.drone_data[d_id].get("heartbeat", current_time)
            elapsed = current_time - last_heartbeat
            battery = self.drone_data[d_id].get("battery", 0)

            if elapsed >= 5.0:
                self.drone_data[d_id]["status"] = "DEAD"
            elif battery < self.minimum_estimated_battery:
                self.drone_data[d_id]["status"] = "CHARGE"
            else:
                self.drone_data[d_id]["status"] = "ALIVE"

        while self.unassigned_queue:
            next_task_priority = self.unassigned_queue[0]
            task_info = self.task_data[next_task_priority]
            req_battery = task_info.get("battery_requirements")
            
            eligible_drones = []
            for drone_id, drone_info in self.drone_data.items():
                if (drone_info.get("Availability") == "Yes" and 
                    drone_info.get("status") == "ALIVE" and
                    drone_info.get("battery", 0) >= req_battery):
                    
                    eligible_drones.append((drone_id, drone_info))
            
            if not eligible_drones:
                break
                
            eligible_drones.sort(key=lambda x: x[1].get("battery", 0), reverse=True)
            
            best_drone_id, best_drone_info = eligible_drones[0]
            
            self.assign_task_to_drone(best_drone_id, next_task_priority)
                
            self.unassigned_queue.pop(0)
            best_drone_info["task_id"] = task_info.get("task_id")
            best_drone_info["task_prior_id"] = next_task_priority
            best_drone_info["Availability"] = "No"
            task_info["task_update"] = "Assigned"

        self.check_failures()
        
        self.handle_completions()

    def assign_task_to_drone(self, drone_id, task_priority):
        """Dispatches task goal payloads to targeted drone action servers."""
        task_info = self.task_data[task_priority]
        
        if drone_id == self.drone1_id:
            client = self.drone1_action_client
        else:
            client = self.drone2_action_client
        
        if not client.wait_for_server(timeout_sec=0.1):
            self.get_logger().warn(f"Action server not responding for {drone_id}. Postponing assignment.")
            return
        
        goal_msg = TaskAssign.Goal()
        goal_msg.task_goal_payload = task_info["msg_payload"]
        
        self.get_logger().info(f"Sending Task {task_info['task_id']} ({task_info['task_name']}) to {drone_id}...")
        self.publish_event('ASSIGN_SENT', drone_id, task_priority)
        
        send_goal_future = client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(
            lambda future: self.goal_response_callback(future, drone_id, task_priority)
        )

    def feedback_callback(self, feedback_msg):
        """Called when a drone publishes progress feedback during flight execution."""
        payload = feedback_msg.feedback.task_feedback_payload
        
        self.get_logger().info(
            f"Flight Feedback: Progress={int(payload.progress)}% | State={payload.status}"
        )


    def goal_response_callback(self, future, drone_id, task_id):
        """Called when drone accepts/rejects goal"""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().warn(f"Drone {drone_id} rejected task {task_id}")
            self.publish_event('REJECTED', drone_id, task_id)
            self.unassigned_queue.insert(0, task_id)
            self.task_data[task_id]["task_update"] = "Unassigned"
            self.drone_data[drone_id]["Availability"] = "Yes"
            return
        
        self.get_logger().info(f"Drone {drone_id} accepted task {task_id}")
        self.publish_event('ACCEPTED', drone_id, task_id)
        self.drone_data[drone_id]["goal_handle"] = goal_handle
        
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda future: self.result_callback(future, drone_id, task_id)
        )

    def result_callback(self, future, drone_id, task_id):
        """Called when drone finishes task"""
        status_payload = future.result().result.task_result_payload

        if status_payload.status == "COMPLETED":
            self.get_logger().info(f"Task {task_id} COMPLETED cleanly by {drone_id}")
            self.publish_event('COMPLETED', drone_id, task_id)
            self.drone_data[drone_id]["task_status"] = "Completed"
        else:
            self.get_logger().error(f"Task {task_id} aborted mid-flight with status: {status_payload.status}")
            self.publish_event('FAILED', drone_id, task_id, detail=status_payload.status)

            self.drone_data[drone_id]["task_status"] = None
            self.drone_data[drone_id]["task_id"] = 0
            self.drone_data[drone_id]["task_prior_id"] = 0
            self.drone_data[drone_id]["goal_handle"] = None

            if status_payload.status == "DRONE_DEAD":
                self.get_logger().error(f"{drone_id} confirmed dead — removed from eligible pool.")
                self.drone_data[drone_id]["Availability"] = "No"
                self.drone_data[drone_id]["status"] = "DEAD"
                self.task_data[task_id]["task_update"] = "Unassigned"
                self.unassigned_queue.insert(0, task_id)
                return

            self.drone_data[drone_id]["Availability"] = "Yes"
            self.task_data[task_id]["retry_count"] = self.task_data[task_id].get("retry_count", 0) + 1
            if self.task_data[task_id]["retry_count"] >= self.MAX_RETRIES:
                self.get_logger().error(f"Task {task_id} permanently failed after {self.MAX_RETRIES} attempts.")
                self.task_data[task_id]["task_update"] = "PermanentlyFailed"
                self.publish_event('PERMANENTLY_FAILED', drone_id, task_id)
            else:
                self.task_data[task_id]["task_update"] = "Unassigned"
                self.unassigned_queue.insert(0, task_id)
    def check_failures(self):
        failed_drone_id = None
        running_drone_id = None

        for drone_id, drone_info in list(self.drone_data.items()):
            assigned_prior = drone_info.get("task_prior_id", 0)
            if drone_info.get("Availability") != "No" or assigned_prior == 0:
                continue

            task_info = self.task_data.get(assigned_prior)
            if not task_info or task_info.get("task_update") != "Assigned":
                continue

            battery = drone_info.get("battery", 0)
            req_battery = task_info.get("battery_requirements")
            drone_status = drone_info.get("status")

            if battery < req_battery or drone_status == "DEAD":
                self.get_logger().error(f"Drone {drone_id} FAULT DETECTED (Status: {drone_status}, Battery: {battery}%)")
                drone_info["task_status"] = "Failed"
                task_info["task_update"] = "Failed"
                failed_drone_id = drone_id
                break

        if failed_drone_id:
            running_drone_id = next((d for d in self.drone_data if d != failed_drone_id), None)

        if failed_drone_id and running_drone_id:
            failed_prior = self.drone_data[failed_drone_id].get("task_prior_id", 0)
            running_prior = self.drone_data[running_drone_id].get("task_prior_id", 0)
            
            if running_prior > failed_prior:
                self.task_data[failed_prior]["task_update"] = "Unassigned"
                self.unassigned_queue.insert(0, failed_prior)
            else:
                self.get_logger().warn(f"Preempting lower task {running_prior} on {running_drone_id} to absorb failed task {failed_prior}")
                self.publish_event('PREEMPTED', running_drone_id, running_prior)  
                self.task_data[failed_prior]["task_update"] = "Unassigned"
                self.task_data[running_prior]["task_update"] = "Unassigned"
                self.unassigned_queue.insert(0, running_prior)
                self.unassigned_queue.insert(0, failed_prior)
                
                active_handle = self.drone_data[running_drone_id].get("goal_handle")
                if active_handle is not None:
                    active_handle.cancel_goal_async()
                
                self.drone_data[running_drone_id]["task_id"] = 0
                self.drone_data[drone_id]["task_prior_id"] = 0
                self.drone_data[running_drone_id]["Availability"] = "Yes"

    def handle_completions(self):
        """Handle completed tasks and free up drones"""
        for drone_id in self.drone_data:
            if self.drone_data[drone_id].get("task_status") == "Completed":
                prior_id = self.drone_data[drone_id].get("task_prior_id")
                self.task_data[prior_id]["task_update"] = "Completed"
                
                self.drone_data[drone_id]["task_id"] = 0
                self.drone_data[drone_id]["task_prior_id"] = 0
                self.drone_data[drone_id]["task_status"] = None  
                self.drone_data[drone_id]["Availability"] = "Yes"
                self.drone_data[drone_id]["goal_handle"] = None
    def publish_event(self, event_type, drone_id=None, task_priority=None, real_task_id=None, detail=''):
        payload = {
            'event_type': event_type,
            'drone_id': drone_id,
            'task_priority': task_priority,
            'task_id': real_task_id,
            'detail': detail,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.event_pub.publish(msg)
def main(args=None):
    rclpy.init(args=args)
    node = task_manager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()