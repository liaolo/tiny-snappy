"""Limits that hold whatever the model says. The body has its own on top (brain-guard.h in the firmware)."""
import collections
import time


class Limits:
    def __init__(self, cfg, place, clock=time.monotonic):
        self.c, self.place, self.clock = cfg, place, clock     # place: "floor", "border" or "table"
        self.times = collections.deque()
        self.moving = 0.0                                      # seconds of movement since the last rest
        self.last = clock()                                    # when the last movement ended
        self.rest_until = 0.0

    def refuse(self, name, args, saw_picture):
        """None if this movement may run, else the reason, which the model gets to read."""
        now = self.clock()
        while self.times and now - self.times[0] > 60:
            self.times.popleft()
        if name == "posture" and args["position"] == "sit":
            return None                                        # resting is always allowed
        if now < self.rest_until:
            return f"The servos are cooling down for {self.rest_until - now:.0f} more seconds. Wait."
        if len(self.times) >= self.c["moves_a_minute"]:
            return "Enough movements for this minute. Wait."
        if name in ("walk", "turn") and self.place == "table":
            return "You are on a table and can't see its edge: no walking or turning."
        if name == "walk" and args["direction"] != "backward" and not saw_picture:
            return "You had no picture just now, so don't walk. Turning is fine."
        return None

    def shorten(self, name, args):
        if name == "walk" and args["direction"] in ("forward", "backward"):
            return {**args, "seconds": min(args["seconds"], self.c[args["direction"] + "_s"])}
        return args

    def did(self, seconds, hard=False):
        """hard: the claws-up movements, near the most the hip servos can do. They count three times."""
        now = self.clock()
        self.times.append(now)
        self.moving = max(0.0, self.moving - max(0.0, now - self.last) * 0.5) + seconds * (3 if hard else 1)     # standing still cools slowly
        self.last = now + seconds
        if self.moving >= self.c["walk_before_rest_s"]:
            self.moving = 0.0
            self.rest_until = now + seconds + self.c["rest_s"]

    def resting(self):
        return self.clock() < self.rest_until


class Pace:
    """At most n requests in any 60 seconds."""
    def __init__(self, n, clock=time.monotonic):
        self.n, self.clock, self.times = n, clock, collections.deque()

    def wait(self):
        now = self.clock()
        while self.times and now - self.times[0] >= 60:
            self.times.popleft()
        return 0.0 if len(self.times) < self.n else 60 - (now - self.times[0])

    def took(self):
        self.times.append(self.clock())
