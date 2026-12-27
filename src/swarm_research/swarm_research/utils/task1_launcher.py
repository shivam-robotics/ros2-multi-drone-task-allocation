import math
def task1_launch(
        battery_health,
        get_current_pos,
        get_sim_time,
        base_coor,
        target_coor,
        task_params,
        tolerance=0.05
):
    x,y,z=base_coor
    x1,y1,z1=target_coor
    current_state="FLY_TO_TARGET"
    _,_,estimated_time,_=task_params
    battery=battery_health
    hover_start_time=None
    progress=0
    mission_start_time=get_sim_time()
    SPEED = 2.0
    while True:
        cx,cy,cz=get_current_pos()
        elapsed_time = get_sim_time()-mission_start_time
        
        if elapsed_time >= estimated_time and current_state != "COMPLETED":
            current_state = "TIMEOUT"
            yield (0.0, 0.0, 0.0), -1, battery
            return
            
        if current_state=="FLY_TO_TARGET":
            ex,ey,ez=x1-cx,y1-cy,z1-cz
            dist = math.sqrt((ex**2) + (ey**2) + (ez**2))
            if dist>tolerance:
                norm = math.sqrt(ex**2 + ey**2 + ez**2)
                yield (ex/norm * SPEED, ey/norm * SPEED, ez/norm * SPEED),None,None
            else:
                current_state="HOVER_TIME"
                progress+=30
                battery-=5
                hover_start_time=get_sim_time()
                yield(0.0,0.0,0.0),progress,battery
        elif current_state=="HOVER_TIME":
            if get_sim_time()-hover_start_time>=10:
                battery-=10
                progress+=40
                current_state="RETURN_TO_BASE"
                yield None ,progress,battery
            else:
                yield (0.0,0.0,0.0),None,None
        
        elif current_state=="RETURN_TO_BASE":
            ex,ey,ez=x-cx,y-cy,z-cz
            dist = math.sqrt((ex**2) + (ey**2) + (ez**2))
            if dist>tolerance:
                norm = math.sqrt(ex**2 + ey**2 + ez**2)
                yield (ex/norm * SPEED, ey/norm * SPEED, ez/norm * SPEED),None,None
            else:
                progress+=30
                battery-=5
                current_state="COMPLETED"
                yield(0.0,0.0,0.0),progress,battery
        else:
            yield(0.0,0.0,0.0),progress,battery
            return
                
