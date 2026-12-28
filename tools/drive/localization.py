"""Fail closed if the localization heartbeat is missing or stale."""
from math import isfinite
import time


class MotionGuard:
    def __init__(self):
        self.state = 'INIT'
        self.received = None
        self.global_valid = False
        self.scale = 0.

    def update(self, state, local_valid, global_valid, scale, now=None):
        self.received = time.monotonic() if now is None else now
        self.state = state
        self.global_valid = local_valid and global_valid
        self.scale = max(0., min(1., scale)) if local_valid and isfinite(scale) else 0.

    def fresh(self, now=None):
        stamp = time.monotonic() if now is None else now
        return self.received is not None and 0 <= stamp-self.received <= .3

    def limit(self, command, *, map_goal=False, now=None):
        v, w, brake = command
        if brake or not self.fresh(now) or not self.scale or (map_goal and not self.global_valid):
            return 0., 0., True
        return v*self.scale, w*self.scale, False
