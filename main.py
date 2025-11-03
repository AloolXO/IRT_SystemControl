# main.py
# Пример использования системы управления

import time
import threading
import sys

# Импортируем классы
from DifferentialDriveRobotClass import DifferentialDriveRobot
from DataLogger import DataLogger
from RobotControl import RobotControl
from RobotState import RobotState


def main():
    print("="*50)
    print("Система управления роботом (v2 - по образцу v1)")
    print("="*50)
    
    # 1. Инициализация логгера
    logger = DataLogger(filename="robot_session.jsonl")
    
    # 2. Инициализация робота (моторов)
    # Используем значения по умолчанию, если не указаны
    try:
        drive_robot = DifferentialDriveRobot()
    except Exception as e:
        print(f"!!! КРИТИЧЕСКАЯ ОШИБКА ИНИЦИАЛИЗАЦИИ DifferentialDriveRobot: {e}")
        print("Программа будет остановлена.")
        return

    # 3. Инициализация контроллера
    try:
        controller = RobotControl(drive_robot, logger)
    except Exception as e:
        print(f"!!! КРИТИЧЕСКАЯ ОШИБКА ИНИЦИАЛИЗАЦИИ RobotControl: {e}")
        drive_robot.cleanup()
        return

    # 4. Запуск потоков
    try:
        controller.start()
        print("\n[MAIN] Потоки запущены. Ожидание 2 секунды...")
        time.sleep(2)
        
        # 5. Установка цели
        target_x, target_y = 1.0, 1.0 # Цель: (1.0м, 1.0м)
        controller.goTo(target_x, target_y)
        print(f"[MAIN] Отправлена команда: goTo({target_x}, {target_y})")
        
        # 6. Основной цикл
        start_time = time.time()
        while (time.time() - start_time) < 30: # Работаем 30 секунд
            state = controller.getState()
            fsm_state = controller.getFSMState()
            
            print(f"[MAIN] Состояние FSM: {fsm_state.name} | {state}")
            
            if fsm_state.name == 'IDLE' and controller.getCurrentTarget() is None:
                print("[MAIN] Робот достиг цели и перешел в IDLE. Завершение.")
                break
                
            time.sleep(1.0)
            
    except KeyboardInterrupt:
        print("\n[MAIN] Получен сигнал остановки (Ctrl+C).")
    except Exception as e:
        print(f"\n[MAIN] Критическая ошибка в основном цикле: {e}")
        
    finally:
        # 7. Остановка и очистка
        print("\n[MAIN] Завершение работы...")
        controller.stop()
        print("[MAIN] Работа завершена.")
        print(f"[MAIN] Лог сохранен в: {logger.get_filename()}")
        print("="*50)

if __name__ == "__main__":
    main()
