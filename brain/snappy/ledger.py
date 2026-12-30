"""Counts every request and every cent, in brain/logs/usage.jsonl. The money is set aside before a request goes out and put
right afterwards; if an answer never comes, it stays counted. If the file can't be written, nothing is asked."""
import datetime
import json
import os
import uuid

from .config import Problem


class CapReached(Exception):
    pass


class Ledger:
    def __init__(self, path, dollars_a_day, requests_a_day, today=datetime.date.today):
        self.path, self.max_usd, self.max_n, self.today = path, dollars_a_day, requests_a_day, today
        self.entries = {}
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists():
            for n, line in enumerate(path.read_text(encoding="utf8").splitlines(), 1):
                try:
                    e = json.loads(line)
                    self.entries.setdefault(e["id"], {}).update(day=e["day"], usd=float(e["usd"]))
                except (ValueError, KeyError, TypeError):
                    raise Problem(f"{path} line {n} is damaged. Rename the file to start a new one (today's sum starts again at 0).")

    def used(self):
        d = self.today().isoformat()
        e = [x["usd"] for x in self.entries.values() if x["day"] == d]
        return len(e), sum(e)

    def _write(self, e):
        try:
            with open(self.path, "a", encoding="utf8") as f:
                f.write(json.dumps(e) + "\n")
                f.flush()
                os.fsync(f.fileno())
        except OSError as x:
            raise CapReached(f"The cost log can't be written ({x.strerror}), so nothing is asked.")
        self.entries.setdefault(e["id"], {}).update(day=e["day"], usd=e["usd"])

    def reserve(self, model, worst_usd):
        n, usd = self.used()
        if n >= self.max_n:
            raise CapReached(f"{n} requests today: the daily limit in config.toml.")
        if worst_usd > 0 and usd + worst_usd > self.max_usd:
            raise CapReached(f"${usd:.2f} used today: the daily limit of ${self.max_usd:.2f} in config.toml.")
        e = {"id": uuid.uuid4().hex[:12], "day": self.today().isoformat(), "model": model, "usd": round(worst_usd, 6), "state": "asked"}
        self._write(e)
        return e

    def settle(self, e, usd, tokens):
        self._write({**e, "usd": round(usd, 6), "tokens": tokens, "state": "done"})
