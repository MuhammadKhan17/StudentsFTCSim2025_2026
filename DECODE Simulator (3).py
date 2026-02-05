import math,sys
import pygame,random
import pygame.geometry
from pygame._sdl2 import controller

pygame.init()
controller.init()
screen = pygame.display.set_mode((960,720))
running = True
clock = pygame.Clock()
WHEEL_CIRCUMFRENCE = 9.267
WHEEL_RPS = 6.5 #rotations per second
FIELD_SIM_SIZE = 600
FIELD_SIZE = 144
FIELD_OFFSET_X = (960-FIELD_SIM_SIZE)/2
FIELD_OFFSET_Y = (720-FIELD_SIM_SIZE)/2
PIXEL_PER_INCH = FIELD_SIM_SIZE/FIELD_SIZE
print(globals())
ROBOT_SIZE = 8.5*PIXEL_PER_INCH
MAX_BALLS = 3
SCALE_INCH_CONVERSION = 0.2 #for ball physics
dt = 0

def linecollision(p1, p2, center, radius):
    # Convert to vector form
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    fx = p1[0] - center[0]
    fy = p1[1] - center[1]

    a = dx**2 + dy**2
    b = 2 * (fx * dx + fy * dy)
    c = fx**2 + fy**2 - radius**2

    discriminant = b**2 - 4 * a * c

    if discriminant < 0:
        return False  # No intersection
    else:
        discriminant = math.sqrt(discriminant)
        t1 = (-b - discriminant) / (2 * a)
        t2 = (-b + discriminant) / (2 * a)

        # Check if either t1 or t2 is within [0, 1] — meaning intersection occurs on the segment
        return (0 <= t1 <= 1) or (0 <= t2 <= 1)

def lineadjust(p1, p2, center, radius):
    # Vector from p1 to p2
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    length_sq = dx**2 + dy**2

    if length_sq == 0:
        return center  # Degenerate segment

    # Project center onto the segment
    t = ((center[0] - p1[0]) * dx + (center[1] - p1[1]) * dy) / length_sq
    t = max(0, min(1, t))  # Clamp to segment

    closest_x = p1[0] + t * dx
    closest_y = p1[1] + t * dy

    # Vector from closest point to center
    vx = center[0] - closest_x
    vy = center[1] - closest_y
    dist = math.hypot(vx, vy)

    if dist == 0:
        # Center is directly on the line — pick a perpendicular direction
        perp_dx = -dy
        perp_dy = dx
        norm = math.hypot(perp_dx, perp_dy)
        vx = perp_dx / norm
        vy = perp_dy / norm
    else:
        # Normalize vector
        vx /= dist
        vy /= dist

    # Move center to be radius away from the line
    new_center = (
        closest_x + vx * (radius),
        closest_y + vy * (radius)
    )
    return new_center 

def getlinedist(p1,p2,center):
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    length_sq = dx**2 + dy**2

    # Project center onto the segment
    t = ((center[0] - p1[0]) * dx + (center[1] - p1[1]) * dy) / length_sq
    t = max(0, min(1, t))  # Clamp to segment

    closest_x = p1[0] + t * dx
    closest_y = p1[1] + t * dy

    # Vector from closest point to center
    vx = center[0] - closest_x
    vy = center[1] - closest_y
    return math.hypot(vx, vy)


def colcheck_diagline(p1,p2,robot):

    if linecollision(p1,p2,robot.pos,ROBOT_SIZE): 
        robot.pos = pygame.Vector2(lineadjust(p1,p2,robot.pos,ROBOT_SIZE))
        '''if (p2[0]-p1[0])==0:
            offset = 90
        else:
            offset = math.degrees(math.atan((p2[1]-p1[1]) / (p2[0]-p1[0])))
        robot.angle = (round((robot.angle+offset)/90)*90)-offset'''

    #else:
    robot.poly = robot.getpoly()
    offending_point = find_offending_point(p1,p2,robot.poly)
    if not offending_point:
        return
    offending_point_angle = (
        math.floor(
            #math.degrees(
                math.atan2(
                    offending_point[1] - robot.pos.y,
                    offending_point[0] - robot.pos.x
                    )
                #)
            ) - robot.angle
        ) % 360

    line_angle = math.degrees(math.atan2(p2[1]-p1[1],p2[0]-p1[0]))

   # print('m',line_angle)

    #offending_point_angle += line_angle
    #offending_point_angle %= 360

    dist = getlinedist(p1,p2,robot.pos)
    #print(dist)
    
    corner_offsets = [315, 225, 135, 45]
    
    best_offset = min(
        corner_offsets,
        key=lambda off: abs((off - (offending_point_angle-line_angle) + 180) % 360 - 180)
    )
    try:
        theta1 = math.degrees(math.acos(dist/(ROBOT_SIZE*math.sqrt(2))))
    except ValueError:
        print(f"Collision Error occured: detected distance was {dist}, exceeds threshold of {ROBOT_SIZE*math.sqrt(2)}",file=sys.stderr)
        return #invalid collision
    theta2 = (360 - theta1)
    reference = ((robot.angle + line_angle) + best_offset) % 360
    deg = theta1 if (abs(
            (theta1 - reference + 180) % 360 - 180
        )<abs(
            (theta2 - reference + 180) % 360 - 180
            )) else theta2
    robot.angle = (round(deg - best_offset) - line_angle) % 360
        
        
def polycollide(poly1, poly2):
    "Used for scoring collisions"
    poly2len = len(poly2)
    for p in poly1:
        sides = []
        for i in range(poly2len):
            sides.append(line_side(poly2[i],poly2[(i+1)%poly2len],p)<0)
            
        if all(sides) == any(sides):
            return True
    
                    


def line_side(A, B, P):
    return (P[0] - A[0]) * (B[1] - A[1]) - (P[1] - A[1]) * (B[0] - A[0])

def projection_t(A, B, P):
    AB = (B[0] - A[0], B[1] - A[1])
    AP = (P[0] - A[0], P[1] - A[1])
    dot = AB[0]*AP[0] + AB[1]*AP[1]
    len2 = AB[0]*AB[0] + AB[1]*AB[1]
    return dot / len2

def find_offending_point(A, B, points):
    # Step 1: classify by side of infinite line
    signs = [(line_side(A, B, p), p) for p in points]
    pos = [p for s,p in signs if s > 0]
    neg = [p for s,p in signs if s < 0]

    # Step 2: find the odd one out by sign
    if len(pos) == 1:
        candidate = pos[0]
    elif len(neg) == 1:
        candidate = neg[0]
    else:
        return None  # no unique crossing

    # Step 3: ensure the crossing is within the segment
    t = projection_t(A, B, candidate)
    if 0 <= t <= 1:
        return candidate  # true segment crossing
    else:
        return None  # across infinite line but not the segment


def linesquareintersect(line_a, line_b, square_points):
    
    point_relatives = [(((p[0] - line_a[0]) * (line_b[1] - line_a[1]) - (p[1] - line_a[1]) * (line_b[0] - line_a[0]))<0,p) for p in square_points]
    offense = min(point_relatives,key=lambda p: [i[0] for i in point_relatives].count(p[0]))
    #print(point_relatives,offense)
    if offense == max(point_relatives,key=lambda p: [i[0] for i in point_relatives].count(p[0])):
        return
    print(point_relatives,offense)
    return offense[1]
    

def rotate_vector(v, theta):
    cos_t, sin_t = math.cos(theta), math.sin(theta)
    return pygame.Vector2(v.x * cos_t - v.y * sin_t,
                          v.x * sin_t + v.y * cos_t)

def squarecollide(robot, line):
    if not linesquareintersect(line[0],line[1],robot.poly):
        return
    d = (line[1] - line[0]).normalize()
    line_angle = math.atan2(d.y, d.x)

    # find closest side
    best_diff = float("inf")
    best_delta = 0

    for i in range(len(robot.poly)):
        p1 = pygame.Vector2(robot.poly[i])
        p2 = pygame.Vector2(robot.poly[(i+1) % len(robot.poly)])
        side_vec = p2 - p1
        side_angle = math.atan2(side_vec.y, side_vec.x)

        # normalize difference to [-pi, pi]
        diff = math.atan2(math.sin(line_angle - side_angle),
                          math.cos(line_angle - side_angle))

        if abs(diff) < abs(best_diff):
            best_diff = diff
            best_delta = diff

    # rotate square so closest side aligns
    if abs(best_diff) > math.radians(0.5):  # half a degree tolerance
        robot.angle += math.degrees(best_delta)

    # rebuild polygon
    robot.poly = robot.getpoly()

class Robot:
    def __init__(r):
        r.pos = pygame.Vector2(960-FIELD_OFFSET_X-ROBOT_SIZE,300)
        r.old_pos = r.pos.copy()
        r.left_power = 0
        r.right_power = 0
        r.angle = 270
        r.angle_delta = 0
        r.temp_angle = r.angle
        r.balls = []
        r.poly = r.getpoly()

    def update(r,dt):
        r.old_pos = r.pos.copy()
        total_dist_moved = (WHEEL_CIRCUMFRENCE*WHEEL_RPS*dt)
        total_deg_turned = math.degrees(2*total_dist_moved/ROBOT_SIZE)
        radius = ((r.left_power) + r.right_power)*0.5*total_dist_moved*PIXEL_PER_INCH
        theta = ((-r.left_power) + r.right_power)/2
        old_angle = r.angle
        r.angle += theta*total_deg_turned
        r.angle %= 360
        r.angle_delta = r.angle - old_angle
        r.pos.x += radius * math.sin(math.radians(r.angle))
        r.pos.y += radius * math.cos(math.radians(r.angle))
        r.poly = r.getpoly()
        

    def getpoly(r):
        theta = math.radians(-r.angle)
        corners = [
            (-ROBOT_SIZE, -ROBOT_SIZE),
            ( ROBOT_SIZE, -ROBOT_SIZE),
            ( ROBOT_SIZE,  ROBOT_SIZE),
            (-ROBOT_SIZE,  ROBOT_SIZE)
        ]
        rotated = []
        for dx, dy in corners:
            rx = math.cos(theta) * dx - math.sin(theta) * dy + r.pos.x
            ry = math.sin(theta) * dx + math.cos(theta) * dy + r.pos.y
            rotated.append((rx, ry))
        return rotated

class Ball:
    onfield = []
    def __init__(b,pos,green=False):
        b.pos = pygame.Vector2(pos)
        b.vel = pygame.Vector2()
        b.outball = False
        b.green = green
        Ball.onfield.append(b)

    def update(b,dt):
        '''
        if (dist := math.hypot(robot.pos.x-b.pos.x,robot.pos.y-b.pos.y)) < ROBOT_SIZE + (2.5*PIXEL_PER_INCH) and not b.outball:
            ang = math.atan2(b.pos.y-robot.pos.y,b.pos.x-robot.pos.x)
            b.vel.x += (robot.pos.x + (ROBOT_SIZE + (2.5*PIXEL_PER_INCH)+2)*math.cos(ang)) - b.pos.x
            b.vel.y += (robot.pos.y + (ROBOT_SIZE + (2.5*PIXEL_PER_INCH)+2)*math.sin(ang)) - b.pos.y'''

        if any(polycollide([(b.pos.x,b.pos.y)],sp:=p) for p in [REDGOAL,BLUEGOAL]):
            b.vel.x += 0.5
            if sp == REDGOAL:
                b.vel.y -= 0.2
            else:
                b.vel.y += 0.2
        if any(polycollide([(b.pos.x,b.pos.y)],p) for p in [REDCLASSIFIER,BLUECLASSIFIER]):
            b.vel.x += 2
        
        for ball in (i for i in Ball.onfield if i is not b):
            if (dist := math.hypot(ball.pos.x-b.pos.x,ball.pos.y-b.pos.y)) < (5*PIXEL_PER_INCH)-1:
                ang = math.atan2(b.pos.y-ball.pos.y,b.pos.x-ball.pos.x)
                b.vel.x += (ball.pos.x + ((5*PIXEL_PER_INCH)+2)*math.cos(ang)) - b.pos.x
                b.vel.y += (ball.pos.y + ((5*PIXEL_PER_INCH)+2)*math.sin(ang)) - b.pos.y

        collided = 0

        for i in range(len(robot.poly)):
            if linecollision(robot.poly[i],robot.poly[(i+1)%len(robot.poly)],b.pos,2.5*PIXEL_PER_INCH) and not b.outball:
                b.pos = pygame.Vector2(lineadjust(robot.poly[i],robot.poly[(i+1)%len(robot.poly)],b.pos,2.5*PIXEL_PER_INCH))
                collided = 1
        
        b.pos += b.vel
        b.vel *= 0.8
        
        for p1,p2 in [
                (REDGOAL[1],REDGOAL[2]),
                (BLUEGOAL[1],BLUEGOAL[2]),
                (REDCLASSIFIER[1],REDCLASSIFIER[2]),
                (BLUECLASSIFIER[1],BLUECLASSIFIER[2]),
                ((FIELD_OFFSET_X,FIELD_OFFSET_Y),(FIELD_OFFSET_X,720-FIELD_OFFSET_Y)),
                ((FIELD_OFFSET_X,FIELD_OFFSET_Y),(960-FIELD_OFFSET_X,FIELD_OFFSET_Y)),
                ((960-FIELD_OFFSET_X,FIELD_OFFSET_Y),(960-FIELD_OFFSET_X,720-FIELD_OFFSET_Y)),
                ((FIELD_OFFSET_X,720-FIELD_OFFSET_Y),(960-FIELD_OFFSET_X,720-FIELD_OFFSET_Y))]:
            if linecollision(p1,p2,b.pos,2.5*PIXEL_PER_INCH):
                b.pos = pygame.Vector2(lineadjust(p1,p2,b.pos,2.5*PIXEL_PER_INCH))
                b.vel *= -0.5
                if collided != 0 and collided != 2: #previous collision, cancel momentum to prevent glitching
                    b.vel *= 0
                collided = 2

        if (dist := math.hypot(robot.pos.x-b.pos.x,robot.pos.y-b.pos.y)) < ROBOT_SIZE + (2.5*PIXEL_PER_INCH) and not b.outball:
            ang = math.atan2(b.pos.y-robot.pos.y,b.pos.x-robot.pos.x)
            robot.pos.x = b.pos.x - (ROBOT_SIZE + (2.5*PIXEL_PER_INCH)+2)*math.cos(ang)
            robot.pos.y = b.pos.y - (ROBOT_SIZE + (2.5*PIXEL_PER_INCH)+2)*math.sin(ang)
            if collided != 0:
                b.vel *= 0

        if b.outball:
            b.outball = outtake_active or outtake_delay

class BallProjectile:
    live_projectiles = []
    def __init__(b,pos,field_ang,launch_ang,launch_vel,init_vel,green=False):
        b.pos = pygame.Vector3(pos[0],pos[1],0)
        b.vel = pygame.Vector3()
        b.green = green
        b.dir = field_ang
        b.ang = launch_ang
        b.vel.x = launch_vel*PIXEL_PER_INCH*math.sin(math.radians(field_ang))*math.cos(math.radians(launch_ang))
        
        b.vel.y = launch_vel*PIXEL_PER_INCH*math.cos(math.radians(field_ang))*math.cos(math.radians(launch_ang))
        b.vel.z = launch_vel*math.sin(math.radians(launch_ang))
        
        b.vel.x += init_vel.x
        b.vel.y += init_vel.y
        BallProjectile.live_projectiles.append(b)
        
        
    def update(b,dt):
        b.pos += b.vel*dt
        b.vel.z -= 386.22*dt
        if b.pos.z < 0:
            BallProjectile.live_projectiles.remove(b)
            Ball((b.pos.x,b.pos.y),b.green)

def convert(*points):
    """ Convert inch measurements to screen coordinates """
    newpoints = []
    for p in points:
        newpoints.append((
            (p[1] * PIXEL_PER_INCH) + FIELD_OFFSET_X,
            (p[0] * PIXEL_PER_INCH) + FIELD_OFFSET_Y
             ))
    return tuple(newpoints)

REDGOAL = convert((0,0),(24,0),(6.25,24),(0,24))
BLUEGOAL = convert((144,0),(120,0),(137.75,24),(144,24))

REDCLASSIFIER = convert((0,24),(6.25,24),(6.25,72),(0,72))
BLUECLASSIFIER = convert((144,24),(137.75,24),(137.75,72),(144,72))

REDTUNNEL = convert((137.75,72),(137.75,120))
BLUETUNNEL = convert((6.25,72),(6.25,120))

REDBASE = convert((96,102),(96,120),(114,120),(114,102))
BLUEBASE = convert((29,102),(29,120),(48,120),(48,102))

REDGATE = convert((14,71.5),(24,71.5)),convert((14,72.5),(24,72.5))
BLUEGATE = convert((120,71.5),(130,71.5)),convert((120,72.5),(130,72.5))

LAUNCHZONE1 = convert((0,0),(72,72),(144,0))
LAUNCHZONE2 = convert((48,144),(72,120),(96,144))

LOADZONE1 = convert((0,120),(24,120),(24,144))
LOADZONE2 = convert((144,120),(120,120),(120,144))

SPIKELINES = (
    convert((19,60),(24,60),(29,60)),
    convert((19,84),(24,84),(29,84)),
    convert((19,108),(24,108),(29,108)),
    convert((115,60),(120,60),(125,60)),
    convert((115,84),(120,84),(125,84)),
    convert((115,108),(120,108),(125,108))
    )

for n,spike in enumerate(SPIKELINES):
    for i,p in enumerate(spike):
        Ball(p,i==n or 2-i==n-3)

robot = Robot()
drivemode = 0
offending_point = None
outtake_delay = 0
outtake_active = False
screen.fill('black')

try:
    gamepad = controller.Controller(0)
    gp_enabled = True
except:
    gp_enabled = False

while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    robot.angle_delta = 0
    robot.left_power = 0
    robot.right_power = 0
    if gp_enabled:
        y = -round(gamepad.get_axis(pygame.CONTROLLER_AXIS_LEFTY)/32767,1)
        x = round(gamepad.get_axis(pygame.CONTROLLER_AXIS_LEFTX)/32767,1)
        ry = -round(gamepad.get_axis(pygame.CONTROLLER_AXIS_RIGHTY)/32767,1)
        rx = round(gamepad.get_axis(pygame.CONTROLLER_AXIS_RIGHTX)/32767,1)
        #if gamepad.get_button(pygame.CONTROLLER_BUTTON_LEFTSHOULDER):
        #    print(x,y,ry,rx)

        if gamepad.get_button(pygame.CONTROLLER_BUTTON_DPAD_UP):
            drivemode = 0
        elif gamepad.get_button(pygame.CONTROLLER_BUTTON_DPAD_DOWN):
            drivemode = 1
        elif gamepad.get_button(pygame.CONTROLLER_BUTTON_DPAD_LEFT):
            drivemode = 2
        
        denominator = max(abs(y)+abs(x)+abs(rx),1)
        
        if drivemode == 0: #split arcade
            robot.left_power = (y + rx) / denominator
            robot.right_power = (y - rx) / denominator
        elif drivemode == 1: #arcade
            robot.left_power = (y + x) / denominator
            robot.right_power = (y - x) / denominator
        elif drivemode == 2: #tank
            robot.left_power = y
            robot.right_power = ry

        intake_active = gamepad.get_button(pygame.CONTROLLER_BUTTON_RIGHTSHOULDER)
        
        outtake_active = gamepad.get_axis(pygame.CONTROLLER_AXIS_TRIGGERRIGHT) > 0 and not intake_active

        cannon_active = gamepad.get_button(pygame.CONTROLLER_BUTTON_LEFTSHOULDER)
        
    else:
        keys = pygame.key.get_pressed()
        if keys[pygame.K_w]:
            robot.left_power += 1
            robot.right_power += 1
        if keys[pygame.K_s]:
            robot.left_power += -1
            robot.right_power += -1
        if keys[pygame.K_d]:
            robot.left_power += 1
            robot.right_power += -1
        if keys[pygame.K_a]:
            robot.left_power += -1
            robot.right_power += 1
            

        intake_active = keys[pygame.K_q]
        
        outtake_active = keys[pygame.K_e] and not intake_active

        cannon_active = keys[pygame.K_x]

        if keys[pygame.K_o]:
            while len(robot.balls)<MAX_BALLS:
                b = Ball((0,0),random.choice([True,False]))
                b.onfield.remove(b)
                robot.balls.append(b)


        robot.left_power /= max(abs(robot.left_power),abs(robot.right_power),1)
        robot.right_power /= max(abs(robot.left_power),abs(robot.right_power),1)
        
    robot.update(dt)
    if intake_active and len(robot.balls) < MAX_BALLS:
        for b in Ball.onfield:
            if math.hypot(robot.pos.x-b.pos.x,robot.pos.y-b.pos.y) < ROBOT_SIZE+(2.5*PIXEL_PER_INCH):
                Ball.onfield.remove(b)
                robot.balls.append(b)
            if len(robot.balls) >= MAX_BALLS:
                break

    if outtake_active and outtake_delay <= 0 and robot.balls:
        outtake_delay = 1
        outball = robot.balls.pop()
        Ball.onfield.append(outball)
        print(robot.angle)
        outball.outball = True
        outball.pos.x = robot.pos.x - (ROBOT_SIZE - (5*PIXEL_PER_INCH))*math.cos(math.radians(robot.angle+90))
        outball.pos.y = robot.pos.y + (ROBOT_SIZE - (5*PIXEL_PER_INCH))*math.sin(math.radians(robot.angle+90))
        outball.vel.x = -8*math.cos(math.radians(robot.angle+90))
        outball.vel.y = 8*math.sin(math.radians(robot.angle+90))
    
    if outtake_delay > 0:
        outtake_delay = max(outtake_delay-dt,0)

    if cannon_active and len(BallProjectile.live_projectiles)==0 and len(robot.balls)>0 and (polycollide(robot.poly,LAUNCHZONE1) or polycollide(robot.poly,LAUNCHZONE2)):
        #BallProjectile(pos,field_ang,launch_ang,launch_vel,init_vel,green=False)
            
        BallProjectile(robot.pos,robot.angle,84,200,(robot.pos-robot.old_pos)/dt,robot.balls.pop(0).green)
    [b.update(dt) for b in Ball.onfield]
    [b.update(dt) for b in BallProjectile.live_projectiles]
    
    colcheck_diagline(REDGOAL[1],REDGOAL[2],robot)
    colcheck_diagline(BLUEGOAL[1],BLUEGOAL[2],robot)

    colcheck_diagline(BLUECLASSIFIER[1],BLUECLASSIFIER[2],robot)
    colcheck_diagline(REDCLASSIFIER[1],REDCLASSIFIER[2],robot)

    
    
    clamp_pos_x = pygame.math.clamp(robot.pos.x, FIELD_OFFSET_X + ROBOT_SIZE, 960-FIELD_OFFSET_X - ROBOT_SIZE)
    if clamp_pos_x != robot.pos.x:
        #if not robot.has_rotated: robot.angle = round(robot.angle/90)*90
        robot.pos.x = clamp_pos_x

    robot.angle -= robot.angle_delta
    robot.poly = robot.getpoly()
    unclamped_points_x = [(i,pygame.math.clamp(i[0], FIELD_OFFSET_X, 1 + 960 - FIELD_OFFSET_X)<i[0]) for i in robot.poly if pygame.math.clamp(i[0], FIELD_OFFSET_X, 1 + 960 - FIELD_OFFSET_X) != i[0]]
    
    if unclamped_points_x:
        offending_point = unclamped_points_x[0][0]
        #print(unclamped_points_x[0][1])
        #print(unclamped_points_x,robot.poly)
        oldrobang = robot.angle
        
        offending_point_angle = (
            math.floor(
                #math.degrees(
                    math.atan2(
                        offending_point[1] - robot.pos.y,
                        offending_point[0] - robot.pos.x
                        )
                    #)
                ) - robot.angle
            ) % 360
        
        #'''
        corner_offsets = [315, 225, 135, 45]
        

        # pick the offset that matches which corner is offending
        best_offset = min(
            corner_offsets,
            key=lambda off: abs((off - offending_point_angle + 180) % 360 - 180)
        )

        
        if unclamped_points_x[0][1]:
            theta1 = math.degrees(math.acos(((960-FIELD_OFFSET_X)-robot.pos.x)/(ROBOT_SIZE*math.sqrt(2))))
        else:
            theta1 = math.degrees(math.acos((robot.pos.x-FIELD_OFFSET_X)/(ROBOT_SIZE*math.sqrt(2))))
        theta2 = (360 - theta1)
        reference = (robot.angle + best_offset) % 360
        #pygame.draw.circle(screen,'green',(robot.pos.x + (ROBOT_SIZE*math.sqrt(2)*math.cos(best_offset)),robot.pos.y + (ROBOT_SIZE*math.sqrt(2)*math.sin(best_offset))), 5)
        deg = theta1 if (abs(
                (theta1 - reference + 180) % 360 - 180
            )<abs(
                (theta2 - reference + 180) % 360 - 180
                )) else theta2
        #print(f"{theta1} ({abs((theta1 - reference + 180) % 360 - 180)}), {theta2} ({abs((theta2 - reference + 180) % 360 - 180)}) -> {(deg==theta2)+1}")
        #print(reference)
        robot.angle = round(deg - best_offset) % 360


    clamp_pos_y = pygame.math.clamp(robot.pos.y, FIELD_OFFSET_Y + ROBOT_SIZE, 720-FIELD_OFFSET_Y - ROBOT_SIZE)
    if clamp_pos_y != robot.pos.y:
        #if not robot.has_rotated: robot.angle = round(robot.angle/90)*90
        robot.pos.y = clamp_pos_y

    unclamped_points_y = [(i,pygame.math.clamp(i[1], FIELD_OFFSET_Y, 1 + 720 - FIELD_OFFSET_Y)<i[1]) for i in robot.poly if pygame.math.clamp(i[1], FIELD_OFFSET_Y, 1 + 720 - FIELD_OFFSET_Y) != i[1]]
    
    if unclamped_points_y:
        offending_point = unclamped_points_y[0][0]
        #print(unclamped_points_x[0][1])
        #print(unclamped_points_x,robot.poly)
        oldrobang = robot.angle
        
        offending_point_angle = (
            math.floor(
                #math.degrees(
                    math.atan2(
                        offending_point[1] - robot.pos.y,
                        offending_point[0] - robot.pos.x
                        )
                    #)
                ) - robot.angle
            ) % 360
        
        #'''
        corner_offsets = [315, 225, 135, 45]
        

        # pick the offset that matches which corner is offending
        best_offset = min(
            corner_offsets,
            key=lambda off: abs((off - offending_point_angle + 180) % 360 - 180)
        )

        
        if unclamped_points_y[0][1]:
            theta1 = math.degrees(math.acos(((720-FIELD_OFFSET_Y)-robot.pos.y)/(ROBOT_SIZE*math.sqrt(2))))
        else:
            theta1 = math.degrees(math.acos((robot.pos.y-FIELD_OFFSET_Y)/(ROBOT_SIZE*math.sqrt(2))))
        theta2 = (360 - theta1)
        reference = (robot.angle + best_offset) % 360
        #pygame.draw.circle(screen,'green',(robot.pos.x + (ROBOT_SIZE*math.sqrt(2)*math.cos(best_offset)),robot.pos.y + (ROBOT_SIZE*math.sqrt(2)*math.sin(best_offset))), 5)
        deg = theta1 if (abs(
                (theta1 - reference + 180) % 360 - 180
            )<abs(
                (theta2 - reference + 180) % 360 - 180
                )) else theta2
        #print(f"{theta1} ({abs((theta1 - reference + 180) % 360 - 180)}), {theta2} ({abs((theta2 - reference + 180) % 360 - 180)}) -> {(deg==theta2)+1}")
        #print(reference)
        robot.angle = round(deg - best_offset) % 360
    
    robot.angle += robot.angle_delta
    robot.poly = robot.getpoly()

    robot_poly_width = (max(i[0] for i in robot.poly)-min(i[0] for i in robot.poly))/2
    robot_poly_height = (max(i[1] for i in robot.poly)-min(i[1] for i in robot.poly))/2

    if abs(robot.angle_delta) > 1:
        clamp_pos_y = pygame.math.clamp(robot.pos.y, FIELD_OFFSET_Y + robot_poly_height, 720-FIELD_OFFSET_Y - robot_poly_height)
        if clamp_pos_y != robot.pos.y:
            robot.pos.y = clamp_pos_y

        clamp_pos_x = pygame.math.clamp(robot.pos.x, FIELD_OFFSET_X + robot_poly_width, 960-FIELD_OFFSET_X - robot_poly_width)
        if clamp_pos_x != robot.pos.x:
            robot.pos.x = clamp_pos_x
    

    
    robot.poly = robot.getpoly()
    pygame.draw.line(screen,(90,0,0),*REDTUNNEL,width=3)
    pygame.draw.line(screen,(0,0,90),*BLUETUNNEL,width=3)
    [pygame.draw.line(screen,(90,0,0),*gate,width=3) for gate in REDGATE]
    [pygame.draw.line(screen,(0,0,90),*gate,width=3) for gate in BLUEGATE]
    
    [pygame.draw.line(screen,(150,150,150),line[0],line[2],width=3) for line in SPIKELINES]
    pygame.draw.lines(screen,(150,150,150),False,LOADZONE1,width=3)
    pygame.draw.lines(screen,(150,150,150),False,LOADZONE2,width=3)
    pygame.draw.lines(screen,(90,0,0),True,REDBASE,width=3)
    pygame.draw.lines(screen,(0,0,90),True,BLUEBASE,width=3)
    
    pygame.draw.polygon(screen,(80,80,80),LAUNCHZONE1)
    pygame.draw.polygon(screen,(80,80,80),LAUNCHZONE2)
    pygame.draw.polygon(screen,'red',REDGOAL)
    pygame.draw.polygon(screen,'blue',BLUEGOAL)
    pygame.draw.polygon(screen,(180,0,0),REDCLASSIFIER)
    pygame.draw.polygon(screen,(0,0,180),BLUECLASSIFIER)

    [pygame.draw.circle(screen,'green' if b.green else 'purple',b.pos,2.5*PIXEL_PER_INCH) for b in Ball.onfield]
    
    pygame.draw.lines(screen,'white',True,[(FIELD_OFFSET_X,FIELD_OFFSET_Y), (FIELD_OFFSET_X,720-FIELD_OFFSET_Y), (960-FIELD_OFFSET_X,720-FIELD_OFFSET_Y),(960-FIELD_OFFSET_X,FIELD_OFFSET_Y)],4)
    pygame.draw.circle(screen,'white',robot.pos,ROBOT_SIZE)
    pygame.draw.polygon(screen,'white',robot.poly)
    pygame.draw.circle(screen,'red',(robot.pos.x + (ROBOT_SIZE * math.sin(math.radians(robot.angle))), robot.pos.y + (ROBOT_SIZE * math.cos(math.radians(robot.angle)))), 3)
    [pygame.draw.circle(screen,'green' if b.green else 'purple',(b.pos.x,b.pos.y),(2.5*PIXEL_PER_INCH)+(b.pos.z*SCALE_INCH_CONVERSION)) for b in BallProjectile.live_projectiles]
    pygame.display.flip()
    screen.fill('black')

    dt = clock.tick(60) / 1000
    
pygame.quit()
