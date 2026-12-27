import math
def task3_launch(
        battery_health,
        get_current_pos,
        get_sim_time,
        base_coor,
        north_coor,
        east_coor,
        south_coor,
        west_coor,
        task_params,
        tolerance=0.05
):
    x,y,z=base_coor
    x1,y1,z1=north_coor
    x2,y2,z2=east_coor
    x3,y3,z3=south_coor
    x4,y4,z4=west_coor
    _,_,estimated_time,_=task_params
    battery=battery_health
    progress=0
    SPEED = 2.0
    current_state="BASE_TO_NORTH"
    mission_start_time=get_sim_time()
    while True:
        cx,cy,cz=get_current_pos()
        elapsed_time=get_sim_time()-mission_start_time
        
        if elapsed_time >= estimated_time and current_state != "COMPLETED":
            current_state = "TIMEOUT"
            yield (0.0, 0.0, 0.0), -1, battery
            return

        if current_state=="BASE_TO_NORTH":
            ex,ey,ez=x1-cx,y1-cy,z1-cz
            dist=math.sqrt((ex**2) + (ey**2) + (ez**2))
            if dist>tolerance:
                norm = math.sqrt(ex**2 + ey**2 + ez**2)
                yield (ex/norm * SPEED, ey/norm * SPEED, ez/norm * SPEED),None,None
            else:
                battery-=5
                progress+=10
                current_state="NORTH_TO_EAST"
                yield None , progress ,battery
        elif current_state=="NORTH_TO_EAST":
            ex,ey,ez=x2-cx,y2-cy,z2-cz
            dist=math.sqrt((ex**2) + (ey**2) + (ez**2))
            if dist>tolerance:
                norm = math.sqrt(ex**2 + ey**2 + ez**2)
                yield (ex/norm * SPEED, ey/norm * SPEED, ez/norm * SPEED),None,None
            else:
                battery-=5
                progress+=10
                current_state="EAST_TO_SOUTH"
                yield None , progress ,battery
        elif current_state=="EAST_TO_SOUTH":
            ex,ey,ez=x3-cx,y3-cy,z3-cz
            dist=math.sqrt((ex**2) + (ey**2) + (ez**2))
            if dist>tolerance:
                norm = math.sqrt(ex**2 + ey**2 + ez**2)
                yield (ex/norm * SPEED, ey/norm * SPEED, ez/norm * SPEED),None,None
            else:
                battery-=5
                progress+=10
                current_state="SOUTH_TO_WEST"
                yield None , progress ,battery
        elif current_state=="SOUTH_TO_WEST":
            ex,ey,ez=x4-cx,y4-cy,z4-cz
            dist=math.sqrt((ex**2) + (ey**2) + (ez**2))
            if dist>tolerance:
                norm = math.sqrt(ex**2 + ey**2 + ez**2)
                yield (ex/norm * SPEED, ey/norm * SPEED, ez/norm * SPEED),None,None
            else:
                battery-=5
                progress+=10
                current_state="WEST_TO_BASE"
                yield None , progress ,battery

        elif current_state=="WEST_TO_BASE":
            ex,ey,ez=x-cx,y-cy,z-cz
            dist=math.sqrt((ex**2) + (ey**2) + (ez**2))
            if dist>tolerance:
                norm = math.sqrt(ex**2 + ey**2 + ez**2)
                yield (ex/norm * SPEED, ey/norm * SPEED, ez/norm * SPEED),None,None
            else:
                battery-=5
                progress+=10
                current_state="COMPLETED"
                yield (0.0,0.0,0.0) , progress ,battery

        else:
            yield( 0.0,0.0,0.0),progress,battery
            return

