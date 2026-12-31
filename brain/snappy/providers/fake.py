"""No AI at all: a few fixed rules, to try everything without a robot, a key or the internet. One of them looks at the picture."""
import io
import itertools

import numpy as np
from PIL import Image

from . import Reply


def blocked(jpeg):
    """Is something other than floor near, straight ahead? The floor is whatever colour the bottom of the picture has."""
    a = np.asarray(Image.open(io.BytesIO(jpeg)).convert("RGB").resize((48, 64)), float)
    floor = np.median(a[60:, 16:32].reshape(-1, 3), 0)
    shade = lambda p: p / np.maximum(p.sum(-1, keepdims=True), 1)     # its colour without its brightness: floors get darker further off
    other = np.abs(shade(a[42:60, 16:32]) - shade(floor)).sum(-1) > 0.12
    return bool((other.mean(1) > 0.35).any())


class Fake:
    name, paid, news = "pretend AI", False, []

    def choose(self):
        return self.name

    def start(self, system, tools):
        self.turns = itertools.cycle([[("mood", {"name": "focus"}), ("walk", {"direction": "forward", "seconds": 2})],
                                      [("turn", {"direction": "left", "seconds": 1})],
                                      [("mood", {"name": "happy"}), ("wait", {"seconds": 5})]])
        self.last = None

    def worst_cost(self, text, size):
        return 0.0

    def ask(self, text, results=(), jpeg=None, size=None):
        said = text.partition("The person says:")[2].lower()
        if "dance" in said or "תרקוד" in said:
            calls = [("say", {"text": "כן! תראו אותי" if "ת" in said else "Yes! Watch me"}), ("gesture", {"name": "dance"})]
        elif "home" in said or "הביתה" in said:
            calls = [("home", {})]
        elif said:
            calls = [("say", {"text": "Hello! I am only pretending to think"}), ("gesture", {"name": "wave"})]
        else:
            calls = self.last if self.last and any("ask again" in t for _, t in results) else next(self.turns)
            if jpeg and any(n == "walk" for n, _ in calls) and blocked(jpeg):
                calls = [("mood", {"name": "surprised"}), ("turn", {"direction": "left", "seconds": 4})]
        self.last = calls
        return Reply([(None, n, a) for n, a in calls], "", 0.0, {"in": 0, "out": 0})
