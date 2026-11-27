from abc import ABC, abstractmethod

class MouseSink(ABC):
    @abstractmethod
    def move_rel(self, dx: float, dy: float) -> None: ...
    @abstractmethod
    def click(self, button: str = "left") -> None: ...
    @abstractmethod
    def stop(self) -> None: ...
    def close(self) -> None:
        self.stop()
