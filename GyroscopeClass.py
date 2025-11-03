# GyroscopeClass.py
# Копия содержимого v2/GyroscopeClass.py

import smbus
import time
import math

# Заглушка для smbus, так как мы не на Raspberry Pi
class SMBusDummy:
    def __init__(self, port):
        print(f"[Gyroscope] SMBus на порту {port} (Dummy)")
    def write_byte_data(self, addr, reg, val): pass
    def read_i2c_block_data(self, addr, reg):
        # Возвращаем фейковые данные (примерно 100, 100, 100)
        # 100 = 0x64. В 16-битном представлении (0x0064)
        # 6 байт для Gx, Gy, Gz
        return [0x00, 0x64, 0x00, 0x64, 0x00, 0x64]

try:
    import smbus
except ImportError:
    print("[Gyroscope] !!! smbus не найден. Используется заглушка !!!")
    smbus = SMBusDummy


class GyroscopeClass:
    # Регистры MPU-6050
    PWR_MGMT_1 = 0x6B
    GYRO_CONFIG = 0x1B
    ACCEL_CONFIG = 0x1C
    
    # Регистры данных гироскопа
    GYRO_XOUT_H = 0x43
    
    # Чувствительность (FS_SEL)
    # 0: 250 deg/s -> 131.0 LSB/deg/s
    # 1: 500 deg/s -> 65.5 LSB/deg/s
    # 2: 1000 deg/s -> 32.8 LSB/deg/s
    # 3: 2000 deg/s -> 16.4 LSB/deg/s
    
    def __init__(self, port=1, addr=0x68, fs_sel=0):
        self.bus = smbus.SMBus(port)
        self.address = addr
        self.fs_sel = fs_sel
        
        # Выбор чувствительности
        if fs_sel == 0:
            self.LSB_PER_DEG_SEC = 131.0
        elif fs_sel == 1:
            self.LSB_PER_DEG_SEC = 65.5
        elif fs_sel == 2:
            self.LSB_PER_DEG_SEC = 32.8
        elif fs_sel == 3:
            self.LSB_PER_DEG_SEC = 16.4
        else:
            raise ValueError("Неверное значение fs_sel (0-3)")
            
        # Инициализация MPU-6050
        if not isinstance(self.bus, SMBusDummy):
            # Пробуждение MPU-6050
            self.bus.write_byte_data(self.address, self.PWR_MGMT_1, 0)
            # Установка чувствительности гироскопа
            self.bus.write_byte_data(self.address, self.GYRO_CONFIG, fs_sel << 3)
            print(f"[Gyroscope] Инициализация MPU-6050 завершена. FS_SEL={fs_sel}")
        else:
            print("[Gyroscope] Инициализация MPU-6050 (Dummy) завершена.")

    def twos_complement(self, val):
        # Преобразование 16-битного дополнительного кода в знаковое целое
        if val >= 0x8000:
            return -((65535 - val) + 1)
        else:
            return val

    def read_raw_data(self):
        # Чтение 6 байт данных гироскопа (Gx, Gy, Gz)
        # Начиная с регистра GYRO_XOUT_H (0x43)
        data = self.bus.read_i2c_block_data(self.address, self.GYRO_XOUT_H, 6)
        
        # Преобразование в 16-битные значения
        gx_raw = self.twos_complement(data[0] << 8 | data[1])
        gy_raw = self.twos_complement(data[2] << 8 | data[3])
        gz_raw = self.twos_complement(data[4] << 8 | data[5])
        
        return gx_raw, gy_raw, gz_raw

    def read_once(self) -> Tuple[float, float, float]:
        """
        Читает и возвращает угловые скорости (deg/s) по осям X, Y, Z.
        """
        gx_raw, gy_raw, gz_raw = self.read_raw_data()
        
        # Преобразование в deg/s
        gx = gx_raw / self.LSB_PER_DEG_SEC
        gy = gy_raw / self.LSB_PER_DEG_SEC
        gz = gz_raw / self.LSB_PER_DEG_SEC
        
        return gx, gy, gz

    def __str__(self):
        gx, gy, gz = self.read_once()
        return f"Gyro X: {gx:.2f} deg/s\n" + \
               f"Gyro Y: {gy:.2f} deg/s\n" + \
               f"Gyro Z: {gz:.2f} deg/s\n"

# if __name__ == "__main__":
#     gyro = GyroscopeClass()
#     while True:
#         print(gyro)
#         time.sleep(0.1)
