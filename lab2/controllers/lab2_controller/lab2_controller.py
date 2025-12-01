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
    
    # Инициализация устройств
    left_motor = robot.getDevice('left wheel motor')
    right_motor = robot.getDevice('right wheel motor')
    left_motor.setPosition(float('inf'))
    right_motor.setPosition(float('inf'))
    
    gps = robot.getDevice('gps')
    gps.enable(timestep)
    
    # ПИД-регуляторы
    pid_steering = AdvancedPIDController(kp=3.0, ki=0.02, kd=0.8, max_output=3.0)
    pid_speed = AdvancedPIDController(kp=2.0, ki=0.01, kd=0.3, max_output=2.0)
    
    previous_time = robot.getTime()
    
    # Переменные для управления движением по траектории
    waypoints = []  # Список точек траектории
    current_waypoint_index = 0
    waypoint_threshold = 0.05  # Расстояние до точки, при котором считается достигнутой
    
    # Генерация точек траектории
    x_start, x_end = 0.1, 3.0  # Диапазон по X
    num_points = 50
    for i in range(num_points + 1):
        x = x_start + (x_end - x_start) * i / num_points
        y = 2 * math.log10(x) + 1
        waypoints.append((x, y))
    
    # Добавляем обратный путь
    for i in range(num_points, -1, -1):
        x = x_start + (x_end - x_start) * i / num_points
        y = 2 * math.log10(x) + 1
        waypoints.append((x, y))
    
    forward_direction = True
    
    while robot.step(timestep) != -1:
        current_time = robot.getTime()
        dt = current_time - previous_time
        
        # Текущая позиция
        x, y = gps.getValues()[0], gps.getValues()[2]  # Исправлен индекс для получения X и Z координат
        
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
            else:
                current_waypoint_index -= 1
                if current_waypoint_index < 0:
                    current_waypoint_index = 0
                    forward_direction = True
        
        # Угол к целевой точке
        target_angle = math.atan2(target_y - y, target_x - x)
        
        # Текущий угол робота (предполагаем, что робот смотрит по оси X)
        current_angle = 0  
        
        # Ошибка угла
        angle_error = target_angle - current_angle
        
        # Нормализация угла ошибки в диапазон [-pi, pi]
        while angle_error > math.pi:
            angle_error -= 2 * math.pi
        while angle_error < -math.pi:
            angle_error += 2 * math.pi
        
        # Управление поворотом
        steering = pid_steering.compute(angle_error, dt)
        
        # Управление скоростью на основе расстояния до цели
        speed_control = pid_speed.compute(distance_to_target, dt)
        
        # Расчет скоростей с учетом направления
        base_speed = 2.5
        if not forward_direction:
            base_speed = -base_speed  # Двигаемся назад при движении в обратном направлении
        
        left_speed = base_speed - steering + speed_control
        right_speed = base_speed + steering + speed_control
        
        # Применение скоростей
        left_motor.setVelocity(max(-max_speed, min(max_speed, left_speed)))
        right_motor.setVelocity(max(-max_speed, min(max_speed, right_speed)))
        
        # Отладочная информация
        if int(current_time * 10) % 10 == 0:  # Выводим каждые 0.1 секунды
            print(f"Position: ({x:.2f}, {y:.2f}), Target: ({target_x:.2f}, {target_y:.2f}), "
                  f"Distance: {distance_to_target:.3f}, Direction: {'forward' if forward_direction else 'backward'}")
        
        previous_time = current_time

if __name__ == "__main__":
    main()