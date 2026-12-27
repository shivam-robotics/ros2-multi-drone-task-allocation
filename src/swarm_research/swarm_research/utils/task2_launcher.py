import math

def task2_launch(
        get_current_pos,
        get_current_time,
        battery_health,
        task_parameter,
        chargin_coor,
        center_coor,
        tolerance=0.1,
    ):
    x,y,z = center_coor
    x1,y1,z1=chargin_coor
    battery = battery_health
    r1,r2,estimated_time,_=task_parameter
    current_state="FLY_TO_CENTER"
    angle =0.0
    SPEED = 2.0
    task_start_time = get_current_time()
    while True:
        cx,cy,cz=get_current_pos()
        elapsed_time=get_current_time()-task_start_time
        
        if elapsed_time >= estimated_time and current_state != "COMPLETED":
            current_state = "TIMEOUT"
            yield (0.0, 0.0, 0.0), -1, battery
            return

        if current_state=="FLY_TO_CENTER":
            ex,ey,ez=x-cx,y-cy,z-cz
            dist= math.sqrt((ex**2) + (ey**2) + (ez**2))
            if dist>tolerance:
                norm = math.sqrt(ex**2 + ey**2 + ez**2)
                yield (ex/norm * SPEED, ey/norm * SPEED, ez/norm * SPEED),None,None
            else:
                current_state="CENTER_ROTATION"
                battery-=5
                progress=25
                yield None,progress,battery
        
        elif current_state=="CENTER_ROTATION":
            ex= x + (r1*math.cos(angle))
            ey =y + (r1*math.sin(angle))
            ez= z
            angle+=0.5
            if angle>=2*(math.pi):
                angle=0
                if r1<r2:
                    r1+=1
                else:
                    current_state="CHARGE"
                    battery-=20
                    progress=75
                    yield None,progress,battery
            
            dx, dy, dz = ex-cx, ey-cy, ez-cz
            dnorm = math.sqrt(dx**2 + dy**2 + dz**2)
            yield (dx/dnorm * SPEED, dy/dnorm * SPEED, dz/dnorm * SPEED), None, None
        
        elif current_state == "CHARGE":
            ex,ey,ez=x1-cx,y1-cy,z1-cz
            dist=math.sqrt((ex**2) + (ey**2) + (ez**2))
            if dist>tolerance:
                norm = math.sqrt(ex**2 + ey**2 + ez**2)
                yield (ex/norm * SPEED, ey/norm * SPEED, ez/norm * SPEED),None,None
            else:
                battery-=5
                progress=100
                current_state="COMPLETED"
                yield (0.0,0.0,0.0),progress,battery
                
        else:
            yield (0.0,0.0,0.0) , None , None
            return
            
    