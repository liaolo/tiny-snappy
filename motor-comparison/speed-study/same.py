"""Is the usual walk really unchanged? The original library and the copy get the same 400 random orders each; every angle must be the same bit for bit."""
import ctypes as ct
import random
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent; NEW = HERE / "firmware-sprint/sim/lib.cpp"; OLD = HERE.parents[1] / "simple12/firmware/sim/lib.cpp"; f = ct.c_float; OUT = Path(sys.argv[1]); HIGH = 2 if len(sys.argv) < 3 else int(sys.argv[2])      # python same.py OUTDIR 1: usual walk only


def load(src, name):
    p = OUT / name; subprocess.run(["c++", "-std=c++17", "-O1", "-shared", "-fPIC", "-o", str(p), str(src)], check=True); l = ct.CDLL(str(p)); l.make.restype = ct.c_void_p
    for n in ("stop", "dock", "left_dock"): getattr(l, n).argtypes = [ct.c_void_p]
    l.play.argtypes = [ct.c_void_p, ct.c_char_p]; l.go.argtypes = l.reset.argtypes = l.set_style.argtypes = [ct.c_void_p, ct.c_int]; l.set_speed.argtypes = [ct.c_void_p, f]; l.hold.argtypes = [ct.c_void_p, ct.c_int, f]; l.order.argtypes = [ct.c_void_p, ct.c_int, f]; l.tick.argtypes = [ct.c_void_p, ct.POINTER(f), f, ct.c_int]; l.where.argtypes = [ct.c_void_p, ct.POINTER(f)]
    return l


a, b = load(OLD, "old.dylib"), load(NEW, "new.dylib"); r = random.Random(4); ticks = 0; bad = 0; most = 0.0; kinds = {}
for robot in range(40):
    A, B = a.make(), b.make(); docked = robot % 4 == 0
    for l, x in ((a, A), (b, B)): l.reset(x, docked)
    now = 0; doing = b""
    for _ in range(400):
        c = r.randrange(9); v = r.random(); n = r.choice([b"forward", b"backward", b"left", b"right", b"dance", b"wave", b"pinch", b"claws_up", b"look_up"]); g = r.uniform(-15, 15)
        for l, x in ((a, A), (b, B)):
            if c < 3: l.play(x, n); doing = n
            elif c == 3: l.stop(x)
            elif c == 4: l.go(x, int(v * 3))
            elif c == 5: l.dock(x) if v < .5 else l.left_dock(x)
            elif c == 6: l.set_speed(x, .5 + v / 2); l.set_style(x, int(v * HIGH)); now = int(v * HIGH)
            elif c == 7: l.order(x, 1 + int(v * 4), 100 * v - 30)
            else: l.hold(x, int(v * 3), 0.0)
        for _ in range(r.randrange(5, 200)):
            p, q, s, t = (f * 12)(), (f * 12)(), (f * 6)(), (f * 6)(); a.tick(A, p, g, 1); b.tick(B, q, g, 1); a.where(A, s); b.where(B, t); ticks += 1; d = bytes(p) != bytes(q) or bytes(s) != bytes(t); bad += d
            if d: most = max(most, max(abs(x - y) for x, y in zip(p, q))); z = ("high steps" if now else "usual", doing.decode()); kinds[z] = kinds.get(z, 0) + 1
print(f"{ticks} ticks, {ticks / 50 / 3600:.1f} hours of moving, {'usual' if HIGH == 1 else 'usual and high-step'} walks, dock, gestures: {bad} ticks differ, by at most {most:.2f} degrees", kinds)
