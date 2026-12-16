"""Track acquisition and receipt time independently for live feedback."""
import math
import time


class Freshness:
    def __init__(self, node):
        self.node = node
        self.last = {}

    def accept(self, name, msg, timeout, values):
        stamp = msg.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds - ns) * 1e-9
        if not (ns > 0 and 0 <= age <= timeout and all(map(math.isfinite, values))):
            self.last.pop(name, None)
            return False
        if name in self.last and ns <= self.last[name][0]:
            return False
        self.last[name] = (ns, time.monotonic())
        return True

    def fresh(self, name, timeout):
        if name not in self.last:
            return False
        ns, received = self.last[name]
        age = (self.node.get_clock().now().nanoseconds - ns) * 1e-9
        return 0 <= age <= timeout and time.monotonic() - received <= timeout
