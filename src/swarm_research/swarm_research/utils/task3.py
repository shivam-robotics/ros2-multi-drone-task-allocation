from my_robot_interfaces.msg import Task

def get_task3():
    msg = Task()
    msg.task_id=3
    msg.task_type ="Boundary_patrol"
    msg.task_params = [0,0,180,25]
    msg.task_priority = "MEDIUM"
    msg.task_prior = 2
    msg.north = [0,28,0]
    msg.east = [28,0,0]
    msg.south = [0,-28,0]
    msg.west = [-28,0,0]

    return msg
 