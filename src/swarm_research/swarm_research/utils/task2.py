from my_robot_interfaces.msg import Task

def get_task2():
    msg = Task()
    msg.task_id=2
    msg.task_type ="Area_capture"
    msg.task_coordinate = [-4.0,4.0,0.1]
    msg.task_params = [2,5,100,30]
    msg.task_priority = "HIGH"
    msg.task_prior = 1

    return msg
 