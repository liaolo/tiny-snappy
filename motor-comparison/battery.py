"""Runtime estimates from the simulated currents.  python battery.py"""
EFF, USABLE, V = 0.90, 0.80, 7.4       # converter; share of the pack's capacity used down to 6.65 V under load, some ageing included; mean pack voltage
WALK, STAND, CYCLE = 3.14, 1.23, 11.5  # servo A at 5 V: walking at pace 0.7, standing still, and A s for one quick rest down and up (6 and 24 simulated robots)
OLD_E, E_ON, E_REST = 0.50, 0.25, 0.17 # electronics, A at 5 V: two boards as budgeted before; one board looking and talking; one board resting with microphone on
# E: Seeed lists 0.14 A for the XIAO streaming its camera. The eyes' backlights (about 0.06), servo boards and amplifier are our estimates


def mean(kind, new):
    e = E_ON if new else OLD_E
    if kind == "walking non-stop":
        return WALK + e
    if kind == "30 s walk, 60 s rest" or kind == "60 s walk, 30 s rest":
        on, off = (30, 60) if kind.startswith("30") else (60, 30)
        return ((WALK + e) * on + (CYCLE + 3 * e + off * E_REST if new else (STAND + e) * off)) / (on + off + (3 if new else 0))
    if kind == "AI hour, 20 % moving":       # 72 bursts of 10 s; between them 40 s
        return ((WALK + e) * 10 + ((STAND + e) * 6 + CYCLE + 3 * e + 31 * E_REST if new else (STAND + e) * 40)) / 50
    return E_REST if new else e              # sitting, servos off, AI on


print(f"{'':28}" + "".join(f"{c:>16} mAh" for c in (800, 1500, 3000)) + "    (before -> with the new firmware, minutes)")
for k in ("walking non-stop", "30 s walk, 60 s rest", "60 s walk, 30 s rest", "AI hour, 20 % moving", "sitting, AI on"):
    print(f"{k:28}" + "".join(f"{c / 1000 * V * USABLE * EFF / 5 / mean(k, False) * 60:8.0f} -> {c / 1000 * V * USABLE * EFF / 5 / mean(k, True) * 60:5.0f}   " for c in (800, 1500, 3000)) + f"  {mean(k, False):.2f} -> {mean(k, True):.2f} A at 5 V")
