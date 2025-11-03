# RobotState.py

import threading
from typing import Tuple

class RobotState:
    """
    Класс для хранения текущего состояния робота (потокобезопасно).
    """
    def __init__(self):
        self.x: float = 0.0
        self.y: float = 0.0
        self.z: float = 0.0
        self.angle: float = 0.0 # Угол от гироскопа (интегрированный)
        self.angle_mag: float = 0.0 # Угол от магнитометра (отфильтрованный)
        self.lock = threading.RLock()

    def copy(self) -> 'RobotState':
        """Возвращает копию текущего состояния."""
        with self.lock:
            new_state = RobotState()
            new_state.x = self.x
            new_state.y = self.y
            new_state.z = self.z
            new_state.angle = self.angle
            new_state.angle_mag = self.angle_mag
            return new_state

    def get_pos_angle(self) -> Tuple[float, float, float]:
        """Возвращает (x, y, angle) - позицию и угол от гироскопа."""
        with self.lock:
            return (self.x, self.y, self.angle)

    def get_mag_angle(self) -> float:
        """Возвращает угол от магнитометра."""
        with self.lock:
            return self.angle_mag

    def __str__(self):
        with self.lock:
            return f"Pos: ({self.x:.2f}, {self.y:.2f}, {self.z:.2f}) | Angle(Gyro): {self.angle:.1f}° | Angle(Mag): {self.angle_mag:.1f}°"
