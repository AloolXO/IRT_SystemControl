# RobotControl.py
# Реализация v2 по образцу v1

import serial
import re
import time
import math
from typing import Tuple, Optional

# Импортируем базовые классы из v1
from AbstractRobotControl import AbstractRobotControl
# Импортируем классы из v2
from DifferentialDriveRobotClass import DifferentialDriveRobot # Замена DifferentialDriveRobotClass
from MagnetometerSensor import HMC5883L         # Замена MagnetometerSensor
from GyroscopeClass import GyroscopeClass # Гироскоп из v2


class RobotControl(AbstractRobotControl):
    """
    Конкретная реализация AbstractRobotControl, использующая
    классы DifferentialDriveRobot, HMC5883L и GyroscopeClass из v2.
    """
    
    def __init__(self, driveRobot: DifferentialDriveRobot, logger):
        # 1. Вызов __init__ родительского класса
        super().__init__(driveRobot, logger)
        
        # 2. Инициализация UWB (скопировано из v1)
        self.__uwb_ser: Optional[serial.Serial] = None
        self.__uwb_port = '/dev/ttyACM0'
        self.__uwb_baudrate = 115200
        self.__uwb_max_no_data_time = 5.0 # 5 секунд
        self.__uwb_last_valid_time = 0.0
        
        # 3. Инициализация Гироскопа (скопировано из v1, но с GyroscopeClass из v2)
        try:
            # Предполагаем, что GyroscopeClass из v2 имеет схожий интерфейс
            self.gyro_sensor = GyroscopeClass(port=1, addr=0x68)
            print("[RobotControl] GyroscopeClass инициализирован.")
        except Exception as e:
            print(f"[RobotControl] !!! ОШИБКА инициализации гироскопа: {e}")
            print("[RobotControl] !!! Используется заглушка (faking gyro) !!!")
            # Создаем фейковый класс-заглушку, если GyroscopeClass не найден
            class GyroscopeClassFake:
                def __init__(self, *args, **kwargs):
                    print("[ЗАГЛУШКА] GyroscopeClass не найден, используется фейк.")
                def read_once(self): return 0.0, 0.0, 0.0 # x, y, z
            self.gyro_sensor = GyroscopeClassFake()
            
        self.__gyro_last_time = time.time()
        self.__current_angle = 0.0 # Текущий угол в градусах

        # 4. Инициализация Магнитометра (скопировано из v1, но с HMC5883L из v2)
        try:
            # HMC5883L из v2 требует controlRobot для калибровки, передаем driveRobot
            self.mag_sensor = HMC5883L(
                port=1, 
                address=0x1E, 
                gauss=8.1, 
                declination=(7,22), 
                calib_file="/home/ubuntu/IRT_SystemControl/mag_calib.json", # Указываем путь в репозитории
                controlRobot=driveRobot # Передаем объект робота для калибровки
            )
            print("[RobotControl] HMC5883L (Магнитометр) инициализирован.")
        except Exception as e:
            print(f"[RobotControl] !!! ОШИБКА инициализации магнитометра: {e}")
            print("[RobotControl] !!! Используется заглушка (faking mag) !!!")
            # Создаем фейковый класс-заглушку, если HMC5883L не найден
            class HMC5883LFake:
                def __init__(self, *args, **kwargs):
                    print("[ЗАГЛУШКА] HMC5883L не найден, используется фейк.")
                def heading(self): return 0.0
            self.mag_sensor = HMC5883LFake()
        
        # 5. Параметры навигации (скопировано из v1)
        self.turn_threshold = 45.0 # Градусы (если ошибка > этого, разворот на месте)
        self.turn_ki = 0.005       # Коэффициент Интегратора (I)
        self.__nav_I_comp = 0.0    # Накопленная ошибка Интегратора

    # ==================================================================
    # === РЕАЛИЗАЦИЯ АБСТРАКТНЫХ МЕТОДОВ (скопировано из v1) ============
    # ==================================================================

    def setBeaconPosition(self) -> Tuple[float, float, float]:
        """
        Подключается (если нужно), читает и парсит *сырые* данные UWB.
        """
        
        # 1. Проверка необходимости (пере)подключения
        connect_reason = None
        current_time = time.time()
        
        if self.__uwb_ser is None or not self.__uwb_ser.is_open:
            connect_reason = "Начальное подключение"
        elif self.__uwb_last_valid_time > 0 and (current_time - self.__uwb_last_valid_time > self.__uwb_max_no_data_time):
            connect_reason = "Переподключение (timeout)"
            
        if connect_reason:
            print(f"[UWB] {connect_reason} к {self.__uwb_port}...")
            if self.__uwb_ser and self.__uwb_ser.is_open:
                try: self.__uwb_ser.close()
                except Exception as e: print(f"[UWB] Ошибка закрытия старого порта: {e}")
            
            try:
                self.__uwb_ser = serial.Serial(
                    port=self.__uwb_port, 
                    baudrate=self.__uwb_baudrate, 
                    timeout=1
                )
                self.__uwb_ser.write(b'\r\r'); self.__uwb_ser.readline()
                self.__uwb_ser.write(b'les\n')
                self.__uwb_last_valid_time = time.time()
                print("[UWB] Подключение установлено.")
            except serial.SerialException as se:
                self.__uwb_ser = None 
                raise Exception(f"Ошибка подключения UWB: {se}") 

        # 2. Цикл чтения до получения валидной строки
        while True:
            # Используем приватный атрибут из родительского класса
            if not self._AbstractRobotControl__running.is_set():
                raise Exception("Остановка потока UWB по команде.")

            if self.__uwb_ser is None:
                    raise Exception("UWB порт не инициализирован.")

            try:
                if self.__uwb_ser.in_waiting:
                    line = self.__uwb_ser.readline().decode('ascii', errors='ignore').strip()
                    if len(line) > 10:
                        match = re.search(r"\[SOLVE\].*?X:\s*([\d\.\-]+)\s*Y:\s*([\d\.\-]+)", line)
                        if match:
                            x, y = float(match.group(1)), float(match.group(2))
                            self.__uwb_last_valid_time = time.time()
                            return x, y, 0.0 # <-- Успех! Возвращаем СЫРЫЕ данные

                time.sleep(0.005) # Небольшая пауза
                
                if time.time() - self.__uwb_last_valid_time > self.__uwb_max_no_data_time:
                    raise Exception("Таймаут UWB во время ожидания данных")
            
            except serial.SerialException as se:
                self.__uwb_ser = None
                raise Exception(f"Ошибка Serial при чтении: {se}")
            except Exception as e:
                print(f"[UWB] Ошибка парсинга/чтения: {e}") # Пропускаем битую строку


    def setGyroscope(self) -> Tuple[float, float, float]:
        """ Реализация: Чтение *сырых* данных с гироскопа. """
        # Предполагаем, что GyroscopeClass из v2 имеет метод read_once()
        gx, gy, gz = self.gyro_sensor.read_once()
        return (gx, gy, gz)


    def _calculate_heading_gyro(self, gx: float, gy: float, gz_filtered: float) -> Tuple[float, float]:
        """
        Реализация: Интегрирование *отфильтрованной* угловой скорости (Z).
        """
        current_time = time.time()
        dt = current_time - self.__gyro_last_time
        self.__gyro_last_time = current_time
        
        # --- ИНТЕГРИРОВАНИЕ ---
        # Накапливаем изменение угла (градусы)
        self.__current_angle += (gz_filtered * dt)
        
        # --- Нормализация угла в диапазон [0, 360) ---
        self.__current_angle = self.__current_angle % 360.0
        
        # Возвращаем (Текущий угол, Отфильтрованная скорость Z для лога)
        return (self.__current_angle, gz_filtered)


    def setMagnetometer(self) -> float:
        """ 
        Реализация: Чтение *сырого* (но уже вычисленного) курса.
        """
        # Предполагаем, что HMC5883L из v2 имеет метод heading()
        return self.mag_sensor.heading()


    def setVelocity(self, left: float, right: float) -> None:
        """
        Преобразует скорости [-1.0; 1.0] в диапазон [-100; 100]
        и передает их в DifferentialDriveRobot.
        """
        motor_left_speed = left * 100.0
        motor_right_speed = right * 100.0
        
        motor_left_speed = max(min(motor_left_speed, 100.0), -100.0)
        motor_right_speed = max(min(motor_right_speed, 100.0), -100.0)
        
        # Используем приватный атрибут из родительского класса
        drive_robot = self._AbstractRobotControl__driveRobot
        # Предполагаем, что DifferentialDriveRobot из v2 имеет метод set_speed(l, r)
        drive_robot.set_speed(motor_left_speed, motor_right_speed)


    def _compute_navigation(self, x, y, angle, 
                            target_x, target_y, 
                            base_speed, turn_kp
                           ) -> Tuple[float, float, bool]:
        """
        Реализация: PI-регулятор для движения к цели.
        Использует отфильтрованные X, Y и Угол от Гироскопа.
        (Скопировано из v1)
        """
        
        total_turn_command = 0.0
        left_speed = 0.0
        right_speed = 0.0
        
        # 1. Расчеты
        dx = target_x - x
        dy = target_y - y
        distance = math.sqrt(dx**2 + dy**2)
        
        target_angle = (math.atan2(dy, dx) * 180.0 / math.pi) % 360.0
        angle_error = target_angle - angle
        
        if angle_error > 180.0: angle_error -= 360.0
        elif angle_error < -180.0: angle_error += 360.0

        # 2. Проверка прибытия
        if distance < self.getArrivalThreshold(): 
            self.__nav_I_comp = 0.0 
            return (0.0, 0.0, True) 

        
        # 3. P-регулятор (P-controller)
        turn_command_P = angle_error * turn_kp

        # 4. Логика движения
        if abs(angle_error) > self.turn_threshold: 
            # --- РЕЖИМ 1: Разворот на месте ---
            total_turn_command = max(min(turn_command_P, 1.0), -1.0)
            left_speed = total_turn_command
            right_speed = -total_turn_command
            self.__nav_I_comp = 0.0 
        else:
            # --- РЕЖИМ 2: Движение к цели (PI-регулятор) ---
            self.__nav_I_comp += (angle_error * self.turn_ki)
            self.__nav_I_comp = max(min(self.__nav_I_comp, 1.0), -1.0)
            
            turn_command_I = self.__nav_I_comp
            total_turn_command = turn_command_P + turn_command_I
            
            left_speed = base_speed + total_turn_command
            right_speed = base_speed - total_turn_command
            
            left_speed = max(min(left_speed, 1.0), -1.0)
            right_speed = max(min(right_speed, 1.0), -1.0)
            
        # print(f"[NAV_DEBUG] Dist: {distance:.2f} | TgtAng: {target_angle:.1f} | CurAng: {angle:.1f} | Err: {angle_error:.1f} | Turn: {total_turn_command:.2f} | L/R: {left_speed:.2f}/{right_speed:.2f}")

        return (left_speed, right_speed, False)
