from controller import Robot, Motor

# Создание экземпляра робота
robot = Robot()
timestep = 64

# Инициализация моторов
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

# Инициализация ИК-датчиков
ir_left = robot.getDevice("ir_left")
ir_center = robot.getDevice("ir_center")
ir_right = robot.getDevice("ir_right")

ir_left.enable(timestep)
ir_center.enable(timestep)
ir_right.enable(timestep)

# Параметры для следования по линии
BASE_SPEED = 3.0
LINE_THRESHOLD = 400  # Порог для определения линии

print("Запуск робота для следования по линии")
print("Используются ИК-датчики для определения поверхности")

step_count = 0
last_detection = "center"

while robot.step(timestep) != -1:
    step_count += 1
    
    # Чтение значений с датчиков
    left_val = ir_left.getValue()
    center_val = ir_center.getValue()
    right_val = ir_right.getValue()
    
    # Отладочный вывод (раз в 0.5 секунды)
    if step_count % 8 == 0:
        print(f"L:{left_val:5.1f} C:{center_val:5.1f} R:{right_val:5.1f}")
    
    # Определяем, видим ли мы линию (низкие значения = близко к поверхности = черная линия)
    # В Webots для ИК-датчиков: низкие значения = близко к объекту (черная линия поглощает ИК-лучи)
    # высокие значения = далеко от объекта (белая поверхность отражает)
    
    left_on_line = left_val < LINE_THRESHOLD
    center_on_line = center_val < LINE_THRESHOLD
    right_on_line = right_val < LINE_THRESHOLD
    
    # Логика следования по линии
    if center_on_line:
        # Центральный датчик на линии
        left_speed = BASE_SPEED
        right_speed = BASE_SPEED
        last_detection = "center"
        if step_count % 15 == 0:
            print("Центр на линии - еду прямо")
            
    elif left_on_line and not right_on_line:
        # Только левый на линии
        left_speed = BASE_SPEED * 0.3
        right_speed = BASE_SPEED * 1.2
        last_detection = "left"
        if step_count % 12 == 0:
            print("Левый на линии - поворот направо")
            
    elif right_on_line and not left_on_line:
        # Только правый на линии
        left_speed = BASE_SPEED * 1.2
        right_speed = BASE_SPEED * 0.3
        last_detection = "right"
        if step_count % 12 == 0:
            print("Правый на линии - поворот налево")
            
    elif left_on_line and right_on_line:
        # Оба крайних на линии
        left_speed = BASE_SPEED * 0.8
        right_speed = BASE_SPEED * 0.8
        last_detection = "center"
        if step_count % 15 == 0:
            print("Широкая линия - медленно вперед")
            
    else:
        # Линия не обнаружена - поиск
        search_speed = BASE_SPEED * 0.6
        
        if last_detection == "left":
            # Последний раз видели слева - ищем налево
            left_speed = -search_speed
            right_speed = search_speed
            if step_count % 20 == 0:
                print("Поиск - поворот налево")
        elif last_detection == "right":
            # Последний раз видели справа - ищем направо
            left_speed = search_speed
            right_speed = -search_speed
            if step_count % 20 == 0:
                print("Поиск - поворот направо")
        else:
            # По умолчанию - поиск налево
            left_speed = -search_speed
            right_speed = search_speed
            if step_count % 20 == 0:
                print("Поиск - поворот налево")
    
    # Применяем скорости
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)

print("Завершено")