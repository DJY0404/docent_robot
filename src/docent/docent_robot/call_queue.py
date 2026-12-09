from collections import deque
import math
from dataclasses import dataclass, field

@dataclass
class CallQueue:
    call_queue: deque = field(default_factory=deque)
    current: str | None = None

    def add(self,place):
        if not self.call_queue:
            self.call_queue.append(place)
            return True
        else:
            if place in self.call_queue:
                return False

            else:
                self.call_queue.append(place)
                return True



    def next(self):
        pass

    def done(self):
        pass

    def clear(self):
        pass 