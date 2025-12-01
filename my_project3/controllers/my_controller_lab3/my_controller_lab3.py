# -*- coding: utf-8 -*-
from controller import Robot
from math import cos, sin
from pid_controller import pid_velocity_fixed_height_controller


DESIRED_HEIGHT = 0.127  
FORWARD_DISTANCE = 0.101

class HeightForwardController:
    def __init__(self, desired_height, forward_distance):
        self.desired_height = desired_height
        self.forward_distance = forward_distance
        self.state = "TAKEOFF"
        self.start_time = None
        self.start_position = None
        self.forward_start_position = None
        self.mission_complete = False
        
    def update(self, current_altitude, current_position, robot_time):
        if self.mission_complete:
            return 0, 0, 0, self.desired_height
            
        if self.state == "TAKEOFF":
            if self.start_time is None:
                self.start_time = robot_time
                self.start_position = current_position
           
            # Проверяем, достигли ли желаемой высоты
            if current_altitude >= self.desired_height - 0.005:
                print(f"Высота достигнута: {current_altitude:.3f} м")
                self.state = "FORWARD"
                self.forward_start_position = current_position
            return 0, 0, 0, self.desired_height
            
        elif self.state == "FORWARD":
            if self.forward_start_position is None:
                self.forward_start_position = current_position
                
            # Вычисляем пройденное расстояние вперед
            distance_traveled = abs(current_position[0] - self.forward_start_position[0])
            
            if distance_traveled >= self.forward_distance:
                self.state = "HOVER"
                self.mission_complete = True
                print("Миссия завершена: достигнута заданная точка")
                return 0, 0, 0, self.desired_height
            else:
                # Двигаемся вперед с постоянной скоростью
                if robot_time % 1 < 0.05:  # Выводим прогресс каждую секунду
                    print(f"Прогресс: {distance_traveled:.3f}/{self.forward_distance:.3f} м")
                return 0.1, 0, 0, self.desired_height
                
        elif self.state == "HOVER":
            # Поддерживаем высоту и позицию
            return 0, 0, 0, self.desired_height
            
        return 0, 0, 0, self.desired_height

if __name__ == '__main__':
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())

    # Initialize motors
    m1_motor = robot.getDevice("m1_motor")
    m1_motor.setPosition(float('inf'))
    m1_motor.setVelocity(-1)
    m2_motor = robot.getDevice("m2_motor")
    m2_motor.setPosition(float('inf'))
    m2_motor.setVelocity(1)
    m3_motor = robot.getDevice("m3_motor")
    m3_motor.setPosition(float('inf'))
    m3_motor.setVelocity(-1)
    m4_motor = robot.getDevice("m4_motor")
    m4_motor.setPosition(float('inf'))
    m4_motor.setVelocity(1)

    # Initialize Sensors
    imu = robot.getDevice("inertial_unit")
    imu.enable(timestep)
    gps = robot.getDevice("gps")
    gps.enable(timestep)
    gyro = robot.getDevice("gyro")
    gyro.enable(timestep)
    camera = robot.getDevice("camera")
    camera.enable(timestep)
    range_front = robot.getDevice("range_front")
    range_front.enable(timestep)
    range_left = robot.getDevice("range_left")
    range_left.enable(timestep)
    range_back = robot.getDevice("range_back")
    range_back.enable(timestep)
    range_right = robot.getDevice("range_right")
    range_right.enable(timestep)

    # Initialize variables
    past_x_global = 0
    past_y_global = 0
    past_time = 0
    first_time = True

    # Crazyflie velocity PID controller
    PID_crazyflie = pid_velocity_fixed_height_controller()
    PID_update_last_time = robot.getTime()

    # Initialize height and forward controller
    controller = HeightForwardController(DESIRED_HEIGHT, FORWARD_DISTANCE)

    # Main loop:
    while robot.step(timestep) != -1:
        dt = robot.getTime() - past_time

        if first_time:
            past_x_global = gps.getValues()[0]
            past_y_global = gps.getValues()[1]
            past_time = robot.getTime()
            first_time = False

        # Get sensor data
        roll = imu.getRollPitchYaw()[0]
        pitch = imu.getRollPitchYaw()[1]
        yaw = imu.getRollPitchYaw()[2]
        yaw_rate = gyro.getValues()[2]
        x_global = gps.getValues()[0]
        v_x_global = (x_global - past_x_global)/dt
        y_global = gps.getValues()[1]
        v_y_global = (y_global - past_y_global)/dt
        altitude = gps.getValues()[2]

        # Get body fixed velocities
        cos_yaw = cos(yaw)
        sin_yaw = sin(yaw)
        v_x = v_x_global * cos_yaw + v_y_global * sin_yaw
        v_y = - v_x_global * sin_yaw + v_y_global * cos_yaw

        # Initialize values - всегда автономный режим
        forward_desired = 0
        sideways_desired = 0
        yaw_desired = 0
        height_desired = DESIRED_HEIGHT

        # Autonomous control for lab work
        forward_auto, sideways_auto, yaw_auto, height_auto = controller.update(
            altitude, [x_global, y_global], robot.getTime())
        
        forward_desired = forward_auto
        sideways_desired = sideways_auto  
        yaw_desired = yaw_auto
        height_desired = height_auto

        # PID velocity controller with fixed height
        motor_power = PID_crazyflie.pid(dt, forward_desired, sideways_desired,
                                        yaw_desired, height_desired,
                                        roll, pitch, yaw_rate,
                                        altitude, v_x, v_y)

        m1_motor.setVelocity(-motor_power[0])
        m2_motor.setVelocity(motor_power[1])
        m3_motor.setVelocity(-motor_power[2])
        m4_motor.setVelocity(motor_power[3])

        past_time = robot.getTime()
        past_x_global = x_global
        past_y_global = y_global