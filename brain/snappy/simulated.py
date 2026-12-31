"""Starts sim/robot.py: the 12-servo robot's own program, on this computer, with simulated legs and a simulated camera."""
import json
import shutil
import subprocess
from pathlib import Path

from .config import HERE, Problem

PYTHON = HERE.parent / ".venv" / "bin" / "python"


def missing():
    """What this computer lacks for it, or None."""
    if not PYTHON.exists(): return "the simulation's folder .venv (README, 'The AI')"
    if not shutil.which("c++"): return "a C++ compiler (on a Mac: xcode-select --install)"
    if not (HERE.parent / "simple12" / "firmware" / "tiny-snappy-12").is_dir(): return "simple12/firmware"
    return None


class Simulated:
    def __init__(self, *args):
        if missing(): raise Problem(f"The simulated robot needs {missing()}.")
        self.p = subprocess.Popen([str(PYTHON), str(Path(HERE) / "sim" / "robot.py"), *map(str, args)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        line = self.p.stdout.readline()
        if not line.startswith("{"):
            raise Problem("The simulated robot did not start: " + self.p.stderr.read()[-600:])
        at = json.loads(line)
        self.body, self.head = at["body"], at["head"]

    def tell(self, **what):
        """wifi=False: it answers nothing from now on. since=t: what it did from then on, 50 rows a second. -> its true place, and how many servos are on."""
        self.p.stdin.write(json.dumps(what) + "\n"); self.p.stdin.flush()
        return json.loads(self.p.stdout.readline())

    def close(self):
        self.p.stdin.close()
        try: self.p.wait(5)
        except subprocess.TimeoutExpired: self.p.kill()
