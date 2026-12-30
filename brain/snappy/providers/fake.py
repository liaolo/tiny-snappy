"""No AI at all: a few fixed rules, to try everything without a robot, a key or the internet."""
import itertools

from . import Reply


class Fake:
    name, paid, news = "pretend AI", False, []

    def choose(self):
        return self.name

    def start(self, system, tools):
        self.turns = itertools.cycle([[("mood", {"name": "focus"}), ("walk", {"direction": "forward", "seconds": 2})],
                                      [("turn", {"direction": "left", "seconds": 1})],
                                      [("mood", {"name": "happy"}), ("wait", {"seconds": 5})]])

    def worst_cost(self, text, size):
        return 0.0

    def ask(self, text, results=(), jpeg=None, size=None):
        said = text.partition("The person says:")[2].lower()
        if "dance" in said or "תרקוד" in said:
            calls = [("say", {"text": "כן! תראו אותי" if "ת" in said else "Yes! Watch me"}), ("gesture", {"name": "dance"})]
        elif said:
            calls = [("say", {"text": "Hello! I am only pretending to think"}), ("gesture", {"name": "wave"})]
        else:
            calls = next(self.turns)
        return Reply([(None, n, a) for n, a in calls], "", 0.0, {"in": 0, "out": 0})
