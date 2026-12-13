"""Bounded LRU of unmodified per-filter numerical results."""

from collections import OrderedDict
from threading import Lock


class FilterCache:
    def __init__(self, limit=256 * 1024**2):
        self.items = OrderedDict()
        self.used = 0
        self.limit = limit
        self.lock = Lock()

    def compute(self, key, fn):
        with self.lock:
            if key in self.items:
                self.items.move_to_end(key)
                return self.items[key][0], True
        result = fn()
        y, extra, _ = result
        size = y.nbytes + sum(x.nbytes for x in extra.values()) + 1024
        if size <= self.limit:
            with self.lock:
                if key not in self.items:
                    while self.used + size > self.limit:
                        self.used -= self.items.popitem(last=False)[1][1]
                    self.items[key] = (result, size)
                    self.used += size
        return result, False
