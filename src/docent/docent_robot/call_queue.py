from collections import deque
import math
from dataclasses import dataclass, field

@dataclass
class CallQueue:
    call_queue: deque = field(default_factory=deque)
    current: str | None = None

    def add(self,place):
        if place == self.current or place in self.call_queue:
            return False
        self.call_queue.append(place)
        return True
        
    def next(self):
        if not self.call_queue:
            return None
        self.current = self.call_queue.popleft()
        return self.current

    def done(self):
        self.current = None

    def clear(self):
        self.current = None
        self.call_queue.clear()