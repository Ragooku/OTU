from controller import Robot
import math

# Константы робота e-puck
TIME_STEP = 64
MAX_SPEED = 6.28
WHEEL_RADIUS = 0.0205  # радиус колеса e-puck в метрах
AXLE_LENGTH = 0.052    # расстояние между колесами в метрах

class EPuckController:
    def __init__(self):
        self.robot = Robot()

        # Инициализация моторов
        self.left_motor = self.robot.getDevice('left wheel motor')
        self.right_motor = self.robot.getDevice('right wheel motor')

        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        # Инициализация энкодеров
        self.left_encoder = self.robot.getDevice('left wheel sensor')
        self.right_encoder = self.robot.getDevice('right wheel sensor')

        self.left_encoder.enable(TIME_STEP)
        self.right_encoder.enable(TIME_STEP)

        # Переменные для одометрии
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_left_pos = 0.0
        self.prev_right_pos = 0.0

        # ПИД параметры для ошибки позиции
        self.kp_pos = 1.5     # Пропорциональный коэффициент
        self.ki_pos = 0.05    # Интегральный коэффициент
        self.kd_pos = 0.2     # Дифференциальный коэффициент

        # ПИД параметры для ошибки угла
        self.kp_angle = 2.5   # Пропорциональный коэффициент
        self.ki_angle = 0.02  # Интегральный коэффициент
        self.kd_angle = 0.15  # Дифференциальный коэффициент

        # Переменные для интегральной и дифференциальной составляющих
        self.integral_error_y = 0.0
        self.integral_error_angle = 0.0
        self.prev_error_y = 0.0
        self.prev_error_angle = 0.0

        self.base_speed = 2.0  # Базовая скорость

        print("PID Контроллер инициализирован")
        print("PID параметры:")
        print(f"Position: Kp={self.kp_pos}, Ki={self.ki_pos}, Kd={self.kd_pos}")
        print(f"Angle: Kp={self.kp_angle}, Ki={self.ki_angle}, Kd={self.kd_angle}")

    def update_odometry(self):
        #Обновление позиции робота с помощью энкодеров
        # Текущие позиции энкодеров
        left_pos = self.left_encoder.getValue()
        right_pos = self.right_encoder.getValue()

        # Разница позиций с предыдущего шага
        delta_left = (left_pos - self.prev_left_pos) * WHEEL_RADIUS
        delta_right = (right_pos - self.prev_right_pos) * WHEEL_RADIUS

        # Сохранение текущих позиций для следующего шага
        self.prev_left_pos = left_pos
        self.prev_right_pos = right_pos

        # Линейное и угловое перемещение
        delta_distance = (delta_left + delta_right) / 2.0
        delta_theta = (delta_right - delta_left) / AXLE_LENGTH

        # Обновление позиции и ориентации
        self.theta += delta_theta
        self.x += delta_distance * math.cos(self.theta)
        self.y += delta_distance * math.sin(self.theta)

        # Нормализация угла
        while self.theta > math.pi:
            self.theta -= 2 * math.pi
        while self.theta < -math.pi:
            self.theta += 2 * math.pi

        return self.x, self.y, self.theta

    def desired_trajectory(self, x):
        #траектория: y = 2*log10(x) + 1
        if x <= 0:
            return 1.0  # При x <= 0 возвращаем константу, так как логарифм не определен
        return 2 * math.log10(x) + 1

    def desired_derivative(self, x):
        #Производная траектории: dy/dx = 2/(x*ln(10))
        if x <= 0:
            return 0.0  # При x <= 0 производная равна 0
        return 2 / (x * math.log(10))

    def reset_pid(self):
        #Сброс интегральных и предыдущих ошибок
        self.integral_error_y = 0.0
        self.integral_error_angle = 0.0
        self.prev_error_y = 0.0
        self.prev_error_angle = 0.0

    def calculate_control_pid(self, x, y, theta, dt):
        #ПИД-регулятор для следования по траектории

        # Желаемая позиция на траектории
        y_desired = self.desired_trajectory(x)
        dy_dx = self.desired_derivative(x)

        # Угол касательной к траектории
        desired_angle = math.atan2(dy_dx, 1.0)

        # Ошибки
        error_y = y_desired - y
        error_angle = desired_angle - theta

        # Нормализация ошибки угла в диапазон [-pi, pi]
        while error_angle > math.pi:
            error_angle -= 2 * math.pi
        while error_angle < -math.pi:
            error_angle += 2 * math.pi

        # ИНТЕГРАЛЬНАЯ составляющая (накапливаем ошибку)
        self.integral_error_y += error_y * dt
        self.integral_error_angle += error_angle * dt

        # Ограничение интегральной составляющей (антивиндуп)
        max_integral = 2.0
        self.integral_error_y = max(min(self.integral_error_y, max_integral), -max_integral)
        self.integral_error_angle = max(min(self.integral_error_angle, max_integral), -max_integral)

        # ДИФФЕРЕНЦИАЛЬНАЯ составляющая (производная ошибки)
        derivative_y = (error_y - self.prev_error_y) / dt if dt > 0 else 0.0
        derivative_angle = (error_angle - self.prev_error_angle) / dt if dt > 0 else 0.0

        # Сохраняем текущие ошибки для следующего шага
        self.prev_error_y = error_y
        self.prev_error_angle = error_angle

        # ПИД-регулятор для позиции
        pos_correction = (self.kp_pos * error_y +
                         self.ki_pos * self.integral_error_y +
                         self.kd_pos * derivative_y)

        # ПИД-регулятор для угла
        angle_correction = (self.kp_angle * error_angle +
                           self.ki_angle * self.integral_error_angle +
                           self.kd_angle * derivative_angle)

        # Суммарная коррекция (комбинируем обе ошибки)
        angular_correction = angle_correction + 0.7 * pos_correction

        # Ограничение коррекции
        angular_correction = max(min(angular_correction, 4.0), -4.0)

        # Расчет скоростей колес
        left_speed = self.base_speed - angular_correction
        right_speed = self.base_speed + angular_correction

        # Ограничение скоростей
        left_speed = max(min(left_speed, MAX_SPEED), -MAX_SPEED)
        right_speed = max(min(right_speed, MAX_SPEED), -MAX_SPEED)

        # Отладочная информация
        debug_info = {
            'error_y': error_y,
            'error_angle': error_angle,
            'integral_y': self.integral_error_y,
            'integral_angle': self.integral_error_angle,
            'derivative_y': derivative_y,
            'derivative_angle': derivative_angle,
            'pos_correction': pos_correction,
            'angle_correction': angle_correction
        }

        return left_speed, right_speed, debug_info

    def set_motor_speeds(self, left_speed, right_speed):
        #Установка скоростей моторов
        self.left_motor.setVelocity(left_speed)
        self.right_motor.setVelocity(right_speed)

    def run(self):
        #Основной цикл управления
        print("Запуск робота EPuck")
        print("Формула: y = 2*log10(x) + 1")
        print("Time\tX\t\tY\t\tY_des\t\tError\t\tI_error")

        step_count = 0
        last_time = self.robot.getTime()

        # Ждем первый шаг симуляции для инициализации энкодеров
        self.robot.step(TIME_STEP)
        self.prev_left_pos = self.left_encoder.getValue()
        self.prev_right_pos = self.right_encoder.getValue()

        # Сброс ПИД при старте
        self.reset_pid()

        while self.robot.step(TIME_STEP) != -1:
            # Текущее время и разница времени
            current_time = self.robot.getTime()
            dt = current_time - last_time
            last_time = current_time

            # Обновление позиции через одометрию
            x, y, theta = self.update_odometry()

            # Вычисление управления с ПИД-регулятором
            left_speed, right_speed, debug_info = self.calculate_control_pid(x, y, theta, dt)

            # Установка скоростей моторов
            self.set_motor_speeds(left_speed, right_speed)

            # Вывод информации каждые 25 шагов
            if step_count % 25 == 0:
                y_desired = self.desired_trajectory(x)
                error = abs(y - y_desired)
                print(f"{current_time:.1f}\t{x:.3f}\t{y:.3f}\t{y_desired:.3f}\t{error:.3f}\t{debug_info['integral_y']:.3f}")

            step_count += 1

            # Остановка после прохождения определенного расстояния
            if x > 3.0:  # остановка после x = 3 метра
                self.set_motor_speeds(0, 0)
                print("\nМаршрут закончен!")
                print(f"Финальная позиция: x={x:.3f}, y={y:.3f}")
                print(f"Ошибка: {abs(y - self.desired_trajectory(x)):.3f}")
                break

# Создание и запуск контроллера
controller = EPuckController()
controller.run()