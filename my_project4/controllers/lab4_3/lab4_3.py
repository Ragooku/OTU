"""Simple Pick and Place Controller - Python Version"""
from controller import Robot, Camera, Motor, DistanceSensor, PositionSensor
import sys

# состояния
WAITING, PICKING, ROTATING, DROPPING, ROTATE_BACK = 0, 1, 2, 3, 4

class SimplePickPlaceController:
    def __init__(self, speed=2.0):
        self.robot = Robot()
        self.timestep = 32
        
        self.counter = 0
        self.state = WAITING
        self.target_positions = [-1.570796, -1.87972, -2.139774, -2.363176, -1.50971]
        self.speed = speed
        
        # Инициализация устройств
        self.setup_devices()
        
    def setup_devices(self):
        # Инициализация устройств
        # Gripper моторы (3 пальчика)
        self.hand_motors = [
            self.robot.getDevice("finger_1_joint_1"),
            self.robot.getDevice("finger_2_joint_1"),
            self.robot.getDevice("finger_middle_joint_1")
        ]
        
        # UR5e моторы рук
        self.ur_motors = [
            self.robot.getDevice("shoulder_pan_joint"),
            self.robot.getDevice("shoulder_lift_joint"),
            self.robot.getDevice("elbow_joint"),
            self.robot.getDevice("wrist_1_joint"),
            self.robot.getDevice("wrist_2_joint")
        ]
        
        # установка velocities(скорости) моторчиков
        for motor in self.ur_motors:
            motor.setVelocity(self.speed)
        

        
        # Сенсоры дистанции
        self.distance_sensor = self.robot.getDevice("distance sensor")
        self.distance_sensor.enable(self.timestep)
        
        # Сенсор позиции
        self.position_sensor = self.robot.getDevice("wrist_1_joint_sensor")
        self.position_sensor.enable(self.timestep)
        
    def run_state_machine(self):
        #основной алгоритм
        if self.counter <= 0:
            if self.state == WAITING:
                distance_value = self.distance_sensor.getValue()
                
                if distance_value < 500:
                    print("Объект найден Запуск алгоритма взятия")
                    self.state = PICKING
                    
                    self.counter = 8
                    
                    # Закрыть руку
                    print("Закрытие руки")
                    for motor in self.hand_motors:
                        motor.setPosition(0.52)
            
            elif self.state == PICKING:
                print("Перемещение руки к позиции взятия")
                # Перемещение руки к целевой позиции
                for i in range(5):
                    self.ur_motors[i].setPosition(self.target_positions[i])
                self.state = ROTATING
            
            elif self.state == ROTATING:
                position_value = self.position_sensor.getValue()
                
                if position_value < -2.3:
                    self.counter = 8
                    self.state = DROPPING
                    
                    # Открыть руку
                    print("Открываю руку чтобы отпустить объект")
                    for motor in self.hand_motors:
                        motor.setPosition(motor.getMinPosition())
            
            elif self.state == DROPPING:
                print("Возвращаюсь к исходной позиции")
                # Возврат к home позиции
                for i in range(5):
                    self.ur_motors[i].setPosition(0.0)
                self.state = ROTATE_BACK
            
            elif self.state == ROTATE_BACK:
                position_value = self.position_sensor.getValue()
                
                if position_value > -0.1:
                    self.state = WAITING
                    print("Возвращение в состояние ожидания, готов к новому объекту")
        
        self.counter -= 1
    
    def run(self):
        #осн. цикл
        print("Контроллер запущен")
        print("Ожидание объекта")
        
        while self.robot.step(self.timestep) != -1:
            # Run state machine
            self.run_state_machine()


def main():
    speed = 2.0
    if len(sys.argv) == 2:
        try:
            speed = float(sys.argv[1])
        except ValueError:
            print("Неверная скорость аргумента. Использование дефолтной скорости 2.0")
    
    print(f"Старт контроллера, скорость = {speed}")
    
    
    controller = SimplePickPlaceController(speed)
    controller.run()


if __name__ == "__main__":
    main()