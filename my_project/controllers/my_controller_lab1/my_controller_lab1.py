from controller import Robot, Motor, DistanceSensor, Compass
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())

left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')

left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

ps_names = ['ps0', 'ps7']
ps = []
for name in ps_names:
    sensor = robot.getDevice(name)
    sensor.enable(timestep)
    ps.append(sensor)

compass = robot.getDevice('compass')
compass.enable(timestep)

OBSTACLE_THRESHOLD = 80.0
MAX_SPEED = 6.28
TURN_SPEED = 2.0

EAST = 0.0
SOUTH = 1.57
WEST = 3.14
NORTH = -1.57

ANGLE_TOLERANCE = 0.03

current_target_direction = EAST
is_turning = False
obstacle_detected = False
direction_sequence = [EAST, SOUTH, WEST, NORTH]
current_direction_index = 0

def get_compass_angle():
    compass_values = compass.getValues()
    angle = math.atan2(compass_values[0], compass_values[1])
    return angle

def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle

def check_front_obstacle():
    return ps[0].getValue() > OBSTACLE_THRESHOLD or ps[1].getValue() > OBSTACLE_THRESHOLD

def move_forward():
    left_motor.setVelocity(MAX_SPEED)
    right_motor.setVelocity(MAX_SPEED)

def stop():
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

def turn_left():
    left_motor.setVelocity(-TURN_SPEED)
    right_motor.setVelocity(TURN_SPEED)

def get_next_direction():
    global current_direction_index
    current_direction_index = (current_direction_index + 1) % len(direction_sequence)
    return direction_sequence[current_direction_index]

def is_facing_target_direction():
    current_angle = get_compass_angle()
    normalized_current = normalize_angle(current_angle)
    normalized_target = normalize_angle(current_target_direction)
    diff = abs(normalized_current - normalized_target)
    diff = min(diff, 2 * math.pi - diff)
    return diff < ANGLE_TOLERANCE

def get_rotation_direction():
    current_angle = normalize_angle(get_compass_angle())
    target_angle = normalize_angle(current_target_direction)
    diff = target_angle - current_angle
    if diff > math.pi:
        diff -= 2 * math.pi
    elif diff < -math.pi:
        diff += 2 * math.pi
    return 1 if diff > 0 else -1

move_forward()

while robot.step(timestep) != -1:
    if is_turning:
        if is_facing_target_direction():
            stop()
            is_turning = False
            obstacle_detected = False
            for _ in range(5):
                robot.step(timestep)
            move_forward()
        else:
            turn_direction = get_rotation_direction()
            if turn_direction == 1:
                turn_left()
            else:
                left_motor.setVelocity(TURN_SPEED)
                right_motor.setVelocity(-TURN_SPEED)
    else:
        front_obstacle = check_front_obstacle()
        if front_obstacle:
            if not obstacle_detected:
                obstacle_detected = True
            stop()
            for _ in range(3):
                robot.step(timestep)
            current_target_direction = get_next_direction()
            is_turning = True
        else:
            if obstacle_detected:
                obstacle_detected = False
            move_forward()