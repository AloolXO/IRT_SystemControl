# AlphaFilter.py

class AlphaFilter:
    """
    Простой фильтр первого порядка (Alpha-Beta Filter с Beta=0).
    y[k] = alpha * x[k] + (1 - alpha) * y[k-1]
    """
    def __init__(self, alpha: float = 0.5, initial_value: float = 0.0):
        """
        Инициализация фильтра.
        :param alpha: Коэффициент сглаживания (0.0 < alpha <= 1.0).
        :param initial_value: Начальное значение фильтрованного выхода.
        """
        if not (0.0 < alpha <= 1.0):
            raise ValueError("Коэффициент alpha должен быть в диапазоне (0.0, 1.0]")
            
        self.alpha = alpha
        self.__filtered_value = initial_value
        self.__is_initialized = False

    def update(self, new_value: float) -> float:
        """
        Обновляет фильтрованное значение новым входным значением.
        :param new_value: Новое входное значение.
        :return: Новое отфильтрованное значение.
        """
        if not self.__is_initialized:
            self.__filtered_value = new_value
            self.__is_initialized = True
            return self.__filtered_value
            
        self.__filtered_value = self.alpha * new_value + (1.0 - self.alpha) * self.__filtered_value
        return self.__filtered_value

    def get_value(self) -> float:
        """Возвращает текущее отфильтрованное значение."""
        return self.__filtered_value

    def reset(self, initial_value: float = 0.0):
        """Сбрасывает фильтр к начальному значению."""
        self.__filtered_value = initial_value
        self.__is_initialized = False
