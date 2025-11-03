# DataLogger.py

import time
import json
import threading
from typing import Dict, Any

class DataLogger:
    """
    Класс для потокобезопасного логирования данных в файл.
    """
    def __init__(self, filename: str = "robot_log.jsonl"):
        self.filename = filename
        self.lock = threading.Lock()
        self.start_time = time.time()
        
        # Очищаем файл при старте
        with self.lock:
            try:
                with open(self.filename, 'w') as f:
                    f.write("")
                print(f"[Logger] Лог-файл {self.filename} очищен и готов.")
            except Exception as e:
                print(f"[Logger] !!! Ошибка при очистке лог-файла: {e}")

    def log(self, source: str, data: Dict[str, Any]):
        """
        Записывает запись в лог.
        :param source: Источник данных (например, 'UWB', 'GYRO', 'MOTOR').
        :param data: Словарь с данными для записи.
        """
        timestamp = time.time() - self.start_time
        
        log_entry = {
            "time": f"{timestamp:.4f}",
            "source": source,
            "data": data
        }
        
        # Преобразуем в JSON-строку
        json_line = json.dumps(log_entry, ensure_ascii=False)
        
        with self.lock:
            try:
                with open(self.filename, 'a', encoding='utf-8') as f:
                    f.write(json_line + '\n')
            except Exception as e:
                # В случае ошибки логирования, просто выводим в консоль
                print(f"[Logger] !!! Ошибка записи в лог: {e} | Данные: {json_line}")

    def get_filename(self) -> str:
        """Возвращает имя лог-файла."""
        return self.filename

# Конец файла DataLogger.py
