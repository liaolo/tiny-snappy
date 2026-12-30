"""The keyboard, on its own thread: stop works whatever the rest is doing."""
import select
import sys
import threading

HELP = "space = STOP   r = let the AI drive   l = talk without the name   m = microphone on/off   p = one picture   t = type   h = go home to the dock   n = not charging, try again   q = quit"


class Keys:
    def __init__(self, on):
        self.on, self.old, self._run = on, None, False         # on: {key: function}; "t" gets the typed line

    def start(self):
        if not sys.stdin.isatty():
            return False
        import termios
        import tty
        self.termios, self.old = termios, termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin)
        self._run = True
        threading.Thread(target=self._read, daemon=True).start()
        return True

    def close(self):
        self._run = False
        if self.old:
            self.termios.tcsetattr(sys.stdin, self.termios.TCSADRAIN, self.old)

    def _read(self):
        while self._run:
            if not select.select([sys.stdin], [], [], 0.2)[0]:
                continue
            k = sys.stdin.read(1).lower()
            k = " " if k in ("\x1b", "s", "") else k
            if k == "t":
                self.termios.tcsetattr(sys.stdin, self.termios.TCSADRAIN, self.old)
                line = input("Say to Snappy (Enter sends, an empty line stops the robot): ")
                import tty
                tty.setcbreak(sys.stdin)
                self.on["t"](line) if line.strip() else self.on[" "]()
            elif k in self.on:
                self.on[k]()
