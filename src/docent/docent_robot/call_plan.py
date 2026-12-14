from collections import deque
import math
from dataclasses import dataclass, field

@dataclass
class CallQueue:
    call_queue: deque = field(default_factory=deque)
    current: object = None

    def __len__(self):
        return len(self.call_queue)
    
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

def find_exhibit(x,y,stops, max_dist=1.5):
#작품만 골라내기
    min_exhibit = None
    min_dist = float('inf')
    for stop in stops:
        if stop.alt is None:
            continue
        cx, cy = (stop.x+stop.alt[0])/2,(stop.y+stop.alt[1])/2
#관람객 위치에서 중간점 구하기
        dist = math.hypot(cx-x,cy-y)
        if (dist < min_dist):
            min_exhibit = stop
            min_dist = dist
#가장 가까운 작품 찾기
    return min_exhibit if min_dist< max_dist else None

#max_dist가 중간점 이하면 Stop 아니면 None