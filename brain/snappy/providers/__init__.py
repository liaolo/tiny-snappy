"""One small file per AI service. Each has: start(system, tools), ask(text, results, jpeg, size) -> Reply, worst_cost(...),
name, and paid. To add a service, copy nvidia.py and add a line to make()."""
from dataclasses import dataclass, field


@dataclass
class Reply:
    calls: list = field(default_factory=list)          # [(id, name, arguments)], not yet checked
    text: str = ""
    usd: float = 0.0
    tokens: dict = field(default_factory=dict)
    note: str = ""                                     # why nothing came, if nothing came


class TryLater(Exception):
    """Busy, too many requests, or no connection. after: seconds the service asked for, or None."""
    def __init__(self, text, after=None, charged=False):
        super().__init__(text)
        self.after, self.charged = after, charged      # charged: it may have cost something, so the money stays counted


class GiveUp(Exception):
    """It won't get better by itself: a wrong key, no access, no model left."""


def make(cfg):
    if cfg["ai"]["provider"] == "nvidia":
        from .nvidia import Nvidia
        return Nvidia(cfg["ai"])
    if cfg["ai"]["provider"] == "claude":
        from .claude import Claude
        return Claude(cfg["ai"])
    from .fake import Fake
    return Fake()
