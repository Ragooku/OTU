from controller import Robot, DistanceSensor, Motor
import math

class EPuckController:
    def __init__(self):
        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep())
        
        # Инициализация датчиков
        self.ps_names = ['ps0', 'ps1', 'ps2', 'ps3', 'ps4', 'ps5', 'ps6', 'ps7']
        self.ps = []
        for name in self.ps_names:
            sensor = self.robot.getDevice(name)
            sensor.enable(self.timestep)
            self.ps.append(sensor)
        
        # Инициализация моторов
        self.left_motor = self.robot.getDevice('left wheel motor')
        self.right_motor = self.robot.getDevice('right wheel motor')
        
        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)
        
        # Параметры
        self.OBSTACLE_THRESHOLD = 1000  # 1 метр
        self.MAX_SPEED = 6.28  # максимальная скорость
        
    def get_sensor_values(self):
        """Получить значения всех датчиков расстояния"""
        return [sensor.getValue() for sensor in self.ps]
    
    def detect_obstacle(self, sensor_values):
        """Обнаружить препятствие на расстоянии менее 1 метра"""
        return any(value > self.OBSTACLE_THRESHOLD for value in sensor_values)
    
    def move_forward(self):
        """Движение вперед"""
        self.left_motor.setVelocity(self.MAX_SPEED * 0.5)
        self.right_motor.setVelocity(self.MAX_SPEED * 0.5)
    
    def turn_around(self):
        """Разворот на 180 градусов"""
        self.left_motor.setVelocity(-self.MAX_SPEED * 0.3)
        self.right_motor.setVelocity(self.MAX_SPEED * 0.3)
    
    def stop(self):
        """Остановка"""
        self.left_motor.setVelocity(0)
        self.right_motor.setVelocity(0)
    
    def run(self):
        """Основной цикл управления"""
        turning = False
        turn_start_time = 0
        
        while self.robot.step(self.timestep) != -1:
            sensor_values = self.get_sensor_values()
            obstacle_detected = self.detect_obstacle(sensor_values)
            
            if turning:
                # Продолжаем разворот
                self.turn_around()
                
                # Проверяем, завершен ли разворот (примерно 2 секунды)
                if self.robot.getTime() - turn_start_time > 2.0:
                    turning = False
                    print("Разворот завершен")
            
            elif obstacle_detected:
                # Начинаем разворот
                turning = True
                turn_start_time = self.robot.getTime()
                print(f"Обнаружено препятствие! Значения датчиков: {sensor_values}")
                print("Начинаю разворот...")
            
            else:
                # Движение вперед
                self.move_forward()
                print("Движение вперед")

# Запуск контроллера
if __name__ == "__main__":
    controller = EPuckController()
    controller.run()