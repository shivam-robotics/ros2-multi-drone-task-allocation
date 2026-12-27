from my_robot_interfaces.msg import Task

def get_task1():
    msg = Task()
    msg.task_id =1
    msg.task_type ="Hover"
    msg.task_coordinate = [-8.0,8.0,0.1]
    msg.task_params = [0,0,100,20]
    msg.task_priority = "LOW"
    msg.task_prior = 3

    return msg
 