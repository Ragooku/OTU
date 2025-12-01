from controller import Robot
import math

class AdvancedPIDController:
    def __init__(self, kp, ki, kd, max_output=float('inf')):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_output = max_output
        self.previous_error = 0
        self.integral = 0
        self.integral_limit = 10.0
        
    def compute(self, error, dt):
        # Ограничение интегральной составляющей
        self.integral += error * dt
        self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral))
        
        derivative = (error - self.previous_error) / dt if dt > 0 else 0
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        
        # Ограничение выходного сигнала
        output = max(-self.max_output, min(self.max_output, output))
        self.previous_error = error
        return output

def main():
    robot = Robot()
    timestep = 64
    max_speed = 6.28
    
    # Инициализация моторов e-puck
    left_motor = robot.getDevice('left wheel motor')
    right_motor = robot.getDevice('right wheel motor')
    left_motor.setPosition(float('inf'))
    right_motor.setPosition(float('inf'))
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
    
    # Инициализация датчиков положения колес (энкодеров)
    left_encoder = robot.getDevice('left wheel sensor')
    right_encoder = robot.getDevice('right wheel sensor')
    left_encoder.enable(timestep)
    right_encoder.enable(timestep)
    
    # Параметры робота e-puck
    wheel_radius = 0.0205  # радиус колеса в метрах
    axle_length = 0.052    # расстояние между колесами в метрах
    
    # ПИД-регуляторы
    pid_steering = AdvancedPIDController(kp=3.0, ki=0.02, kd=0.8, max_output=3.0)
    pid_speed = AdvancedPIDController(kp=2.0, ki=0.01, kd=0.3, max_output=2.0)
    
    previous_time = robot.getTime()
    
    # Переменные для одометрии
    x, y = 0.0, 0.0
    theta = 0.0
    prev_left_encoder = left_encoder.getValue()
    prev_right_encoder = right_encoder.getValue()
    
    # Переменные для управления движением по траектории
    waypoints = []  # Список точек траектории
    current_waypoint_index = 0
    waypoint_threshold = 0.05  # Расстояние до точки, при котором считается достигнутой
    
    # Генерация точек траектории (квадрат)
    square_size = 0.3
    waypoints = [
        (0.0, 0.0),
        (square_size, 0.0),
        (square_size, square_size),
        (0.0, square_size),
        (0.0, 0.0)
    ]
    
    forward_direction = True
    
    print(f"Starting square trajectory following with {len(waypoints)} waypoints")
    
    while robot.step(timestep) != -1:
        current_time = robot.getTime()
        dt = current_time - previous_time
        
        # Одометрия - вычисление текущей позиции по энкодерам
        left_encoder_value = left_encoder.getValue()
        right_encoder_value = right_encoder.getValue()
        
        # Вычисление пройденного расстояния каждым колесом (в радианах)
        left_delta = left_encoder_value - prev_left_encoder
        right_delta = right_encoder_value - prev_right_encoder
        
        # Обновление предыдущих значений энкодеров
        prev_left_encoder = left_encoder_value
        prev_right_encoder = right_encoder_value
        
        # Вычисление линейного перемещения каждого колеса (в метрах)
        left_distance = left_delta * wheel_radius
        right_distance = right_delta * wheel_radius
        
        # Вычисление смещения и поворота
        distance = (left_distance + right_distance) / 2.0
        delta_theta = (right_distance - left_distance) / axle_length
        
        # Обновление позиции и ориентации
        x += distance * math.cos(theta)
        y += distance * math.sin(theta)
        theta += delta_theta
        
        # Нормализация угла
        while theta > math.pi:
            theta -= 2 * math.pi
        while theta < -math.pi:
            theta += 2 * math.pi
        
        # Текущая целевая точка
        target_x, target_y = waypoints[current_waypoint_index]
        
        # Расстояние до текущей целевой точки
        distance_to_target = math.sqrt((target_x - x)**2 + (target_y - y)**2)
        
        # Если достигли текущей точки, переходим к следующей
        if distance_to_target < waypoint_threshold:
            if forward_direction:
                current_waypoint_index += 1
                if current_waypoint_index >= len(waypoints):
                    current_waypoint_index = len(waypoints) - 1
                    forward_direction = False
                    print("Reached end of forward path, starting return")
            else:
                current_waypoint_index -= 1
                if current_waypoint_index < 0:
                    current_waypoint_index = 0
                    forward_direction = True
                    print("Reached start, completed full cycle")
        
        # Угол к целевой точке
        target_angle = math.atan2(target_y - y, target_x - x)
        
        # Ошибка угла (разница между желаемым и текущим углом)
        angle_error = target_angle - theta
        
        # Нормализация угла ошибки в диапазон [-pi, pi]
        while angle_error > math.pi:
            angle_error -= 2 * math.pi
        while angle_error < -math.pi:
            angle_error += 2 * math.pi
        
        # Управление поворотом
        steering = pid_steering.compute(angle_error, dt)
        
        # Управление скоростью на основе расстояния до цели
        speed_control = pid_speed.compute(distance_to_target, dt)
        
        # Расчет скоростей
        base_speed = 2.5
        if not forward_direction:
            base_speed = -base_speed  # Двигаемся назад при движении в обратном направлении
        
        left_speed = base_speed - steering
        right_speed = base_speed + steering
        
        # Ограничение скоростей
        left_speed = max(-max_speed, min(max_speed, left_speed))
        right_speed = max(-max_speed, min(max_speed, right_speed))
        
        # Применение скоростей
        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)
        
        # Отладочная информация
        if int(current_time * 10) % 10 == 0:  # Выводим каждую секунду
            print(f"Pos: ({x:.3f}, {y:.3f}), Theta: {theta:.3f}, "
                  f"Target: {current_waypoint_index}, "
                  f"Dist: {distance_to_target:.3f}, "
                  f"Direction: {'forward' if forward_direction else 'backward'}")
        
        previous_time = current_time

if __name__ == "__main__":
    main()