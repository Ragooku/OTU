from controller import Robot, DistanceSensor, Motor

# Создаем робота
robot = Robot()

# Время между шагами симуляции
timestep = 64

# Настраиваем датчики расстояния
ps_names = ['ps0', 'ps1', 'ps2', 'ps3', 'ps4', 'ps5', 'ps6', 'ps7']
ps = []
for name in ps_names:
    sensor = robot.getDevice(name)
    sensor.enable(timestep)
    ps.append(sensor)

# Настраиваем моторы
left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')

left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

# Скорости
max_speed = 19.28
normal_speed = 15.0
turn_speed = 4.0

# Порог обнаружения препятствия
obstacle_distance = 80.0

# Основной цикл
while robot.step(timestep) != -1:
    # Читаем значения датчиков
    ps_values = []
    for i in range(8):
        ps_values.append(ps[i].getValue())
    
    # Проверяем препятствия спереди
    front_obstacle = (ps_values[0] > obstacle_distance or 
                     ps_values[7] > obstacle_distance or
                     ps_values[6] > obstacle_distance or
                     ps_values[1] > obstacle_distance)
    
    # Проверяем препятствия справа
    right_obstacle = (ps_values[2] > obstacle_distance or 
                     ps_values[3] > obstacle_distance)
    
    # Проверяем препятствия слева
    left_obstacle = (ps_values[4] > obstacle_distance or 
                    ps_values[5] > obstacle_distance)
    
    # Логика движения
    if front_obstacle:
        # Если впереди препятствие - поворачиваем
        if not left_obstacle:
            # Поворачиваем налево
            left_motor.setVelocity(-turn_speed)
            right_motor.setVelocity(turn_speed)
        elif not right_obstacle:
            # Поворачиваем направо
            left_motor.setVelocity(turn_speed)
            right_motor.setVelocity(-turn_speed)
        else:
            # Если везде препятствия - едем назад
            left_motor.setVelocity(-normal_speed)
            right_motor.setVelocity(-normal_speed)
    else:
        # Если нет препятствий - едем прямо
        left_motor.setVelocity(normal_speed)
        right_motor.setVelocity(normal_speed)