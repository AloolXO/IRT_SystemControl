# MagnetometerSensor.py
# Копия содержимого v2/Magnit_Class.py для соответствия именам файлов v1

# HMC5888L Magnetometer (Digital Compass) wrapper class
# Based on https://bitbucket.org/thinkbowl/i2clibraries/src/14683feb0f96,
# but uses smbus rather than quick2wire and sets some different init
# params.

import smbus
import math
import time
import sys
import json
import os
from DifferentialDriveRobotClass import DifferentialDriveRobot # Заменено на заглушку

# Заглушка для smbus, так как мы не на Raspberry Pi
class SMBusDummy:
    def __init__(self, port):
        print(f"[Magnetometer] SMBus на порту {port} (Dummy)")
    def write_byte_data(self, addr, reg, val): pass
    def read_i2c_block_data(self, addr, reg):
        # Возвращаем фейковые данные (примерно 100, 100, 100)
        # 100 = 0x64. В 16-битном представлении (0x0064)
        return [0x00, 0x64, 0x00, 0x64, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]

try:
    import smbus
except ImportError:
    print("[Magnetometer] !!! smbus не найден. Используется заглушка !!!")
    smbus = SMBusDummy

# Заглушка для DifferentialDriveRobot, чтобы избежать циклического импорта
class DifferentialDriveRobotDummy:
    def set_speed(self, l, r): print(f"[Magnetometer] Dummy Robot: set_speed({l}, {r})")
    def stop(self): print("[Magnetometer] Dummy Robot: stop()")
    
# try:
#     from DifferentialDriveRobotClass import DifferentialDriveRobot
# except ImportError:
#     print("[Magnetometer] !!! DifferentialDriveRobotClass не найден. Используется заглушка !!!")
#     DifferentialDriveRobot = DifferentialDriveRobotDummy


class HMC5883L:
    __scales = {
        0.88: [0, 0.73],
        1.30: [1, 0.92],
        1.90: [2, 1.22],
        2.50: [3, 1.52],
        4.00: [4, 2.27],
        4.70: [5, 2.56],
        5.60: [6, 3.03],
        8.10: [7, 4.35],
    }

    def __init__(self, port=1, address=0x1E, gauss=1.3, declination=(0, 0), calib_file="mag_calib.json", controlRobot=None):

        
        self.bus = smbus.SMBus(port)
        self.address = address
        self._cal_bias_x = 0.0
        self._cal_bias_y = 0.0
        self._cal_scale_x = 1.0
        self._cal_scale_y = 1.0
        self._calib_file = calib_file
        self._load_calibration(self._calib_file)  # Попытка загрузить калибровку при старте

        
        self.__driveRobot = controlRobot
        print(f"Robot init = {self.__driveRobot}")

        (degrees, minutes) = declination
        self.__declDegrees = degrees
        self.__declMinutes = minutes
        self.__declination = (degrees + minutes / 60) * math.pi / 180

        (reg, self.__scale) = self.__scales[gauss]
        # Заглушка для I2C
        if not isinstance(self.bus, SMBusDummy):
            self.bus.write_byte_data(self.address, 0x00, 0x70)  # 8 Average, 15 Hz, normal measurement
            self.bus.write_byte_data(self.address, 0x01, reg << 5)  # Scale
            self.bus.write_byte_data(self.address, 0x02, 0x00)  # Continuous measurement

    def declination(self):
        return (self.__declDegrees, self.__declMinutes)

    def calibrate(self, ):
        mx_values = []
        my_values = []
        
        if self.__driveRobot is None:
            print("[Калибровка] !!! Робот не передан, калибровка невозможна. !!!")
            return

        self.__driveRobot.set_speed(-30, 30) #жоска крутится
        duration = time.time() + 10 #время записи значений для калибровки
        while time.time() < duration:
            x, y, _ = self.read_data()
            print(f"read data: X={x}, Y={y}")
            mx_values.append(x)
            my_values.append(y)
            time.sleep(0.05)

        # === Min-Max калибровка (только X и Y) === жоские формулы
        min_x, max_x = min(mx_values), max(mx_values)
        min_y, max_y = min(my_values), max(my_values)

        bias_x = (max_x + min_x) / 2.0 #смещение
        bias_y = (max_y + min_y) / 2.0

        range_x = max_x - min_x
        range_y = max_y - min_y

        if range_x == 0 or range_y == 0:
            raise ValueError("[Калибровка] Диапазон измерений нулевой — Лохи, проверьте подключение магнитометра!")

        # Средний радиус (по полуразмахам)
        avg_radius = (range_x + range_y) / 4.0

        scale_x = avg_radius / (range_x / 2.0)
        scale_y = avg_radius / (range_y / 2.0)

        self.set_calibration(bias_x, bias_y, scale_x, scale_y)
        self.save_calibration(self._calib_file)
        self.__driveRobot.stop()
    
    @classmethod
    def getCalibration(cls): return  cls._cal_bias_x, cls._cal_bias_y, cls._cal_scale_x, cls._cal_scale_y
    
    def set_calibration(self, bias_x, bias_y, scale_x=1.0, scale_y=1.0):
        self._cal_bias_x = bias_x
        self._cal_bias_y = bias_y
        self._cal_scale_x = scale_x
        self._cal_scale_y = scale_y

        print(f"[Калибровка] Применена: bias=({bias_x:.2f}, {bias_y:.2f}), scale=({scale_x:.4f}, {scale_y:.4f})")


    def save_calibration(self, filename=None):
        """Сохраняет калибровку в JSON-файл."""
        if filename is None:
            filename = self._calib_file

        calib_data = {
            "bias_x": self._cal_bias_x,
            "bias_y": self._cal_bias_y,
            "scale_x": self._cal_scale_x,
            "scale_y": self._cal_scale_y
        }

        try:
            # Создаем директорию, если она не существует
            os.makedirs(os.path.dirname(filename), exist_ok=True)
            with open(filename, 'w', encoding='utf-8') as f:
                json.dump(calib_data, f, indent=4)
            print(f"[Калибровка] Сохранена в файл: {filename}")
        except Exception as e:
            print(f"[Ошибка] Не удалось сохранить калибровку: {e}")


    def _load_calibration(self, filename=None):
        """Загружает калибровку из JSON-файла, если он существует."""
        if filename is None:
            filename = self._calib_file

        if not os.path.exists(filename):
            print(f"[Калибровка] Файл не найден: {filename}. Используется калибровка по умолчанию.")
            return

        try:
            with open(filename, 'r', encoding='utf-8') as f:
                data = json.load(f)
            self.set_calibration(
                bias_x=data["bias_x"],
                bias_y=data["bias_y"],
                scale_x=data["scale_x"],
                scale_y=data["scale_y"]
            )
            print(f"[Калибровка] Загружена из файла: {filename}")
        except (KeyError, json.JSONDecodeError, IOError) as e:
            print(f"[Ошибка] Не удалось загрузить калибровку из {filename}: {e}")


    def twos_complement(self, val, len):
        # Convert twos compliment to integer
        if (val & (1 << len - 1)):
            val = val - (1 << len)
        return val

    def __convert(self, data, offset):
        val = self.twos_complement(data[offset] << 8 | data[offset + 1], 16)
        if val == -4096: return None
        return round(val * self.__scale, 4)

    def read_data(self):
        # Читаем 6 байт данных (X, Z, Y)
        data = self.bus.read_i2c_block_data(self.address, 0x03, 6) # Регистр 0x03 - X_H
        
        # HMC5883L возвращает данные в порядке X, Z, Y
        x = self.__convert(data, 0) # X_H, X_L
        z = self.__convert(data, 4) # Z_H, Z_L
        y = self.__convert(data, 2) # Y_H, Y_L
        
        return (x, y, z)

    def heading(self):
        (x, y, z) = self.read_data()
        
        # Применяем калибровку
        x_cal = self._cal_scale_x * x - self._cal_bias_x
        y_cal = self._cal_scale_y * y - self._cal_bias_y

        headingRad = math.atan2(y_cal, x_cal)
        headingRad += self.__declination

        # Correct for reversed heading
        if headingRad < 0:
            headingRad += 2 * math.pi

        # Check for wrap and compensate
        elif headingRad > 2 * math.pi:
            headingRad -= 2 * math.pi

        # Convert to degrees from radians
        headingDeg = headingRad * 180 / math.pi
        return headingDeg
        #time.sleep(0.05) # Убрано, т.к. поток AbstractRobotControl сам контролирует частоту

    def degrees(self, headingDeg):
        degrees = math.floor(headingDeg[0])
        minutes = round((headingDeg[1] - degrees) * 60)
        return (degrees, minutes)

    def __str__(self):
        (x, y, z) = self.read_data()
        return "Axis X: " + str(x) + "\n" + \
               "Axis Y: " + str(y) + "\n" + \
               "Axis Z: " + str(z) + "\n" + \
               "Declination: " + str(self.degrees(self.declination())) + "\n" + \
               "Heading: " + str(self.heading()) + "\n"
