# AbstractRobotControl.py

import threading
import time
from abc import ABC, abstractmethod
from enum import Enum
from queue import Queue, Empty
from typing import Tuple, Optional

# Импортируем новый класс фильтра
from AlphaFilter import AlphaFilter

# Предполагается, что эти классы существуют
from DifferentialDriveRobotClass import DifferentialDriveRobot
from DataLogger import DataLogger
from RobotState import RobotState # (Требуется файл RobotState.py)


class RobotFSM(Enum):
    """Конечный автомат для потока навигации."""
    IDLE = 1      # Ожидание
    NAVIGATING = 2 # Движение к цели
    PAUSED = 3     # Пауза (остановка, но цель не сброшена)

class AbstractRobotControl(ABC):
    
    def __init__(self, driveRobot: DifferentialDriveRobot, logger: DataLogger):
        self.__driveRobot = driveRobot
        self.__logger = logger
        
        # --- Состояние робота ---
        self.__state = RobotState()
        self.__state_lock = threading.RLock()
        
        # --- Система управления ---
        self.__running = threading.Event() # Главный флаг "работает/остановлен"
        self._threads: list[threading.Thread] = [] # Список всех потоков
        
        # --- Очереди ---
        self.__motor_queue = Queue(maxsize=1) # Очередь для команд моторам
        self.__target_queue = Queue()         # Очередь целей (X, Y)
        
        # --- Настройки Навигации (потокобезопасные) ---
        self._settings_lock = threading.RLock()
        self._base_speed = 0.3
        self._turn_kp = 0.02
        self._arrival_threshold = 0.05 # 5 см
        
        # --- Состояние FSM (Finite State Machine) ---
        self.__fsm_state = RobotFSM.IDLE
        self.__fsm_lock = threading.RLock()
        self.__fsm_current_target: Optional[Tuple[float, float]] = None
        
        # --- ИНИЦИАЛИЗАЦИЯ ФИЛЬТРОВ ---
        # (Alpha 0.3 - довольно сильная фильтрация для UWB)
        self.__filter_uwb_x = AlphaFilter(alpha=0.3)
        self.__filter_uwb_y = AlphaFilter(alpha=0.3)
        # (Alpha 0.5 - средняя фильтрация для гироскопа)
        self.__filter_gyro_z = AlphaFilter(alpha=0.5)
        # (Alpha 0.2 - сильная фильтрация для компаса, т.к. он шумный)
        self.__filter_mag_h = AlphaFilter(alpha=0.2)
        # ---------------------------------


    # ==================================================================
    # === АБСТРАКТНЫЕ МЕТОДЫ (для реализации в RobotControl.py) =========
    # ==================================================================

    @abstractmethod
    def setBeaconPosition(self) -> Tuple[float, float, float]:
        """(Блокирующий) Возвращает *сырые* (x, y, z) от UWB."""
        pass

    @abstractmethod
    def setGyroscope(self) -> Tuple[float, float, float]:
        """Возвращает *сырые* (gx, gy, gz) от гироскопа."""
        pass

    @abstractmethod
    def _calculate_heading_gyro(self, gx: float, gy: float, gz_filtered: float) -> Tuple[float, float]:
        """Принимает (gx, gy, *отфильтрованный_gz*), 
           возвращает (текущий_угол, gz_для_лога)."""
        pass

    @abstractmethod
    def setMagnetometer(self) -> float:
        """Возвращает *сырой* (0-360) курс от магнитометра."""
        pass
    
    @abstractmethod
    def setVelocity(self, left: float, right: float) -> None:
        """Принимает [-1.0, 1.0], отправляет команды в DifferentialDriveRobot."""
        pass

    @abstractmethod
    def _compute_navigation(self, x, y, angle, 
                            target_x, target_y, 
                            base_speed, turn_kp
                           ) -> Tuple[float, float, bool]:
        """Возвращает (left_speed, right_speed, arrived)."""
        pass

    # ==================================================================
    # === ПОТОКИ (Threads) =============================================
    # ==================================================================

    # --- THREAD #1: UWB Position ---
    def __position_loop(self):
        print("[Thread-1-Pos] Поток UWB запущен.")
        while self.__running.is_set():
            try:
                # 1. Получаем сырые данные
                x_raw, y_raw, z = self.setBeaconPosition()
                
                # 2. Фильтруем данные
                x_filtered = self.__filter_uwb_x.update(x_raw)
                y_filtered = self.__filter_uwb_y.update(y_raw)
                
                # 3. Сохраняем отфильтрованное состояние
                with self.__state_lock:
                    self.__state.x = x_filtered
                    self.__state.y = y_filtered
                    self.__state.z = z
                
                # 4. Логирование (сырые + фильтрованные)
                if self.__logger:
                    self.__logger.log('UWB', {
                        'x': x_filtered, 'y': y_filtered,
                        'x_raw': x_raw, 'y_raw': y_raw
                    })

            except Exception as e:
                print(f"[Thread-1-Pos] Ошибка: {e}")
                time.sleep(1.0) # Пауза перед новой попыткой

    # --- THREAD #2: Gyroscope ---
    def __gyroscope_loop(self):
        print("[Thread-2-Gyro] Поток Гироскопа запущен.")
        while self.__running.is_set():
            try:
                # 1. Получаем сырые данные
                gx_raw, gy_raw, gz_raw = self.setGyroscope()
                
                # 2. Фильтруем Z (рыскание)
                gz_filtered = self.__filter_gyro_z.update(gz_raw)
                
                # 3. Вычисляем угол (интегрируем)
                #    (Передаем отфильтрованный Gz)
                angle, gz_log = self._calculate_heading_gyro(gx_raw, gy_raw, gz_filtered)
                
                # 4. Сохраняем состояние
                with self.__state_lock:
                    self.__state.angle = angle
                
                # 5. Логирование
                if self.__logger:
                    self.__logger.log('GYRO', {
                        'angle': angle, 'gz': gz_log, # gz_log - это обычно gz_filtered
                        'gz_raw': gz_raw
                    })

            except Exception as e:
                print(f"[Thread-2-Gyro] Ошибка: {e}")
            
            time.sleep(0.01) # ~100Hz

    # --- THREAD #3: Magnetometer ---
    def __magnetometer_loop(self):
        print("[Thread-3-Mag] Поток Магнитометра запущен.")
        while self.__running.is_set():
            try:
                # 1. Получаем *сырой* курс (уже вычисленный в HMC5883L)
                angle_mag_raw = self.setMagnetometer()
                
                # 2. Фильтруем курс
                angle_mag_filtered = self.__filter_mag_h.update(angle_mag_raw)

                # 3. Сохраняем отфильтрованное состояние
                with self.__state_lock:
                    self.__state.angle_mag = angle_mag_filtered
                
                # 4. Логирование
                if self.__logger:
                    self.__logger.log('MAG', {
                        'angle_filt': angle_mag_filtered,
                        'angle_raw': angle_mag_raw
                    })

            except Exception as e:
                print(f"[Thread-3-Mag] Ошибка: {e}")
            
            time.sleep(0.02) # 50Hz

    # --- THREAD #4: Motor Control ---
    def _motor_loop(self):
        print("[Thread-4-Motor] Поток Моторов запущен.")
        while self.__running.is_set():
            try:
                left, right = self.__motor_queue.get(timeout=0.1) 
                self.setVelocity(left, right)

                if self.__logger:
                    self.__logger.log('MOTOR', {'L': left, 'R': right})

            except Empty:
                self.setVelocity(0.0, 0.0)
                continue
            except Exception as e:
                print(f"[Thread-4-Motor] Ошибка: {e}")

        print("[Thread-4-Motor] Остановка...")
        self.setVelocity(0.0, 0.0)

    # --- THREAD #5: Navigation (Finite State Machine) ---
    def __navigation_loop(self):
        print("[Thread-5-Nav] Поток Навигации (FSM) запущен.")
        
        while self.__running.is_set():
            try:
                with self.__fsm_lock:
                    current_fsm_state = self.__fsm_state

                # === FSM: IDLE (Ожидание)
                if current_fsm_state == RobotFSM.IDLE:
                    if self.__motor_queue.full():
                        try: self.__motor_queue.get_nowait()
                        except Empty: pass
                    self.__motor_queue.put((0.0, 0.0))

                # === FSM: PAUSED (Пауза)
                elif current_fsm_state == RobotFSM.PAUSED:
                    if self.__motor_queue.full():
                        try: self.__motor_queue.get_nowait()
                        except Empty: pass
                    self.__motor_queue.put((0.0, 0.0))

                # === FSM: NAVIGATING (Движение)
                elif current_fsm_state == RobotFSM.NAVIGATING:
                    if self.__fsm_current_target is None:
                        try:
                            new_target = self.__target_queue.get_nowait()
                            self.__fsm_current_target = new_target
                            print(f"[NAV] Новая цель: {new_target}")
                            if self.__logger:
                                self.__logger.log('HMI_FSM', {'event': 'TARGET_START', 'x': new_target[0], 'y': new_target[1]})
                        
                        except Empty:
                            print("[NAV] Очередь пуста. -> IDLE")
                            self.__fsm_current_target = None
                            with self.__fsm_lock:
                                self.__fsm_state = RobotFSM.IDLE
                            continue 
                    
                    current_base_speed = self.getBaseSpeed()
                    current_turn_kp = self.getTurnKP()
                    
                    s_x, s_y, s_angle = self.getState().get_pos_angle()
                    target_x, target_y = self.__fsm_current_target
                    
                    left_speed, right_speed, arrived = self._compute_navigation(
                        s_x, s_y, s_angle,
                        target_x, target_y,
                        current_base_speed, current_turn_kp
                    )

                    if arrived:
                        print(f"[NAV] Цель (X:{target_x}, Y:{target_y}) достигнута!")
                        if self.__logger:
                            self.__logger.log('HMI_FSM', {'event': 'TARGET_SUCCESS'})
                        
                        self.__fsm_current_target = None
                        self.__motor_queue.put((0.0, 0.0))
                    
                    else:
                        if self.__motor_queue.full():
                            try: self.__motor_queue.get_nowait()
                            except Empty: pass
                        self.__motor_queue.put((left_speed, right_speed))
                        
                        if self.__logger:
                            self.__logger.log('HMI_FSM', {'event': 'NAVIGATING', 'x': s_x, 'y': s_y, 'angle': s_angle})

                # === Обработка очереди целей ===
                if current_fsm_state == RobotFSM.IDLE and not self.__target_queue.empty():
                    with self.__fsm_lock:
                        self.__fsm_state = RobotFSM.NAVIGATING
                        print("[NAV] Переход в NAVIGATING по новой цели.")

            except Exception as e:
                print(f"[Thread-5-Nav] Критическая ошибка: {e}")
                self.stop() # Останавливаем все
                break
            
            time.sleep(0.05) # ~20Hz

    # ==================================================================
    # === ПУБЛИЧНЫЕ МЕТОДЫ ==============================================
    # ==================================================================

    def start(self):
        """Запускает все потоки."""
        if self.__running.is_set():
            print("[Control] Потоки уже запущены.")
            return

        self.__running.set()
        
        # 1. Поток UWB
        t1 = threading.Thread(target=self.__position_loop, name="UWB-Thread")
        self._threads.append(t1)
        
        # 2. Поток Гироскопа
        t2 = threading.Thread(target=self.__gyroscope_loop, name="Gyro-Thread")
        self._threads.append(t2)
        
        # 3. Поток Магнитометра
        t3 = threading.Thread(target=self.__magnetometer_loop, name="Mag-Thread")
        self._threads.append(t3)
        
        # 4. Поток Моторов
        t4 = threading.Thread(target=self._motor_loop, name="Motor-Thread")
        self._threads.append(t4)
        
        # 5. Поток Навигации (FSM)
        t5 = threading.Thread(target=self.__navigation_loop, name="Nav-Thread")
        self._threads.append(t5)
        
        for t in self._threads:
            t.start()
            
        print("[Control] Все потоки запущены.")

    def stop(self):
        """Останавливает все потоки."""
        if not self.__running.is_set():
            print("[Control] Потоки уже остановлены.")
            return
            
        print("[Control] Отправка сигнала остановки...")
        self.__running.clear()
        
        # Очищаем очередь моторов, чтобы поток Motor не ждал
        if self.__motor_queue.full():
            try: self.__motor_queue.get_nowait()
            except Empty: pass
        self.__motor_queue.put((0.0, 0.0)) # Отправляем команду "Стоп"
        
        for t in self._threads:
            t.join(timeout=1.0) # Ждем завершения потока
            if t.is_alive():
                print(f"[Control] !!! Поток {t.name} не завершился вовремя.")
                
        self._threads = []
        print("[Control] Все потоки остановлены.")
        
        # Очистка GPIO должна быть в DifferentialDriveRobot
        self.__driveRobot.cleanup()

    def goTo(self, x: float, y: float):
        """Добавляет новую цель в очередь."""
        self.__target_queue.put((x, y))
        with self.__fsm_lock:
            if self.__fsm_state == RobotFSM.IDLE:
                self.__fsm_state = RobotFSM.NAVIGATING
                print(f"[Control] Установлена цель ({x}, {y}). Переход в NAVIGATING.")
            else:
                print(f"[Control] Цель ({x}, {y}) добавлена в очередь.")

    def pause(self):
        """Ставит навигацию на паузу."""
        with self.__fsm_lock:
            if self.__fsm_state == RobotFSM.NAVIGATING:
                self.__fsm_state = RobotFSM.PAUSED
                print("[Control] Навигация на паузе.")

    def resume(self):
        """Возобновляет навигацию."""
        with self.__fsm_lock:
            if self.__fsm_state == RobotFSM.PAUSED:
                self.__fsm_state = RobotFSM.NAVIGATING
                print("[Control] Навигация возобновлена.")

    def getState(self) -> RobotState:
        """Возвращает текущее состояние робота (потокобезопасно)."""
        with self.__state_lock:
            return self.__state.copy()

    def getBaseSpeed(self) -> float:
        """Возвращает базовую скорость."""
        with self._settings_lock:
            return self._base_speed

    def setBaseSpeed(self, speed: float):
        """Устанавливает базовую скорость (0.0 - 1.0)."""
        with self._settings_lock:
            self._base_speed = max(0.0, min(1.0, speed))

    def getTurnKP(self) -> float:
        """Возвращает коэффициент P-регулятора."""
        with self._settings_lock:
            return self._turn_kp

    def setTurnKP(self, kp: float):
        """Устанавливает коэффициент P-регулятора."""
        with self._settings_lock:
            self._turn_kp = kp

    def getArrivalThreshold(self) -> float:
        """Возвращает порог прибытия (в метрах)."""
        with self._settings_lock:
            return self._arrival_threshold

    def setArrivalThreshold(self, threshold: float):
        """Устанавливает порог прибытия (в метрах)."""
        with self._settings_lock:
            self._arrival_threshold = max(0.0, threshold)

    def getFSMState(self) -> RobotFSM:
        """Возвращает текущее состояние FSM."""
        with self.__fsm_lock:
            return self.__fsm_state

    def getCurrentTarget(self) -> Optional[Tuple[float, float]]:
        """Возвращает текущую цель."""
        with self.__fsm_lock:
            return self.__fsm_current_target

    def getLogger(self) -> DataLogger:
        """Возвращает объект логгера."""
        return self.__logger

    def getDriveRobot(self) -> DifferentialDriveRobot:
        """Возвращает объект управления моторами."""
        return self.__driveRobot

    def __del__(self):
        self.stop()
        
# Конец файла AbstractRobotControl.py
