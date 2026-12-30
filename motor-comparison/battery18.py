"""How long a charge lasts with 18 motors: an estimate, nothing was measured.   python3 battery18.py
Three cases for everything that isn't known: low use, likely, high use. Amperes at 5 V unless it says otherwise.

XIAO ESP32S3 Sense, from wiki.seeedstudio.com/xiao_esp32s3_getting_started (read December 2026): camera page over WiFi 0.14 on average,
0.35 when it takes a picture; 640 x 480 pictures 0.12 (OV3660) to 0.24 (OV2640) on average, 0.6-0.65 at most; recording sound 0.055;
WiFi on 0.11, radio napping 0.044 (both at 3.8 V, with the camera board).
MG90S: data sheets and shops list 4 to 10 mA "idle". Nobody lists it with the power on but no pulses, as when he rests: taken as the same.
Amplifier: 2.4 mA (MAX98357A data sheet). Converter: 2 to 4 mA of its own (Pololu 4091). Eyes and servo boards: our guess."""
WH = 22.0
CASES = ("low use", "likely", "high use")
XIAO = (0.10, 0.16, 0.25)                # resting: listening, a look now and then
EYES = (0.04, 0.06, 0.08)                # the backlights can't be switched off
BOARDS = (0.01, 0.015, 0.02)             # two servo boards, the amplifier
SERVO_IDLE = (18 * .004, 18 * .007, 18 * .010)
REST = [sum(x) for x in zip(XIAO, EYES, BOARDS, SERVO_IDLE)]
MOVING = 0.25                            # XIAO, eyes and boards while he moves, the servos' own idle current is in the next line
WALK, STAND, REST_DOWN_UP = 2.8, 0.97, 8.4    # servos, simulated at 638 g: walking; standing; A s for one quick rest, down and up
# How much of the 22 Wh comes out. Moving stops at 6.8 V under load (or 7.1 V at rest): about 2.4 A from the pack through cells, protection
# board, fuse and plugs. Resting goes on to the converter's switch-off at 6.2 V.
OUT_MOVING, OUT_REST = (0.75, 0.62, 0.50), (0.92, 0.88, 0.80)
EFF_MOVING, EFF_REST = (0.92, 0.90, 0.88), (0.90, 0.87, 0.82)       # the converter; at small currents it wastes more


def cycle(k, walk, rest, stand=0):
    return ((WALK + MOVING) * walk + (STAND + MOVING) * stand + REST_DOWN_UP + 3 * MOVING + rest * REST[k]) / (walk + stand + 3 + rest)


ROWS = (("walking without a break", lambda k: WALK + MOVING, True), ("60 s walk, 30 s rest (after the heat checks)", lambda k: cycle(k, 60, 30), True),
        ("30 s walk, 60 s rest (the firmware's limit)", lambda k: cycle(k, 30, 60), True),
        ("AI at home, moving 20 % of the time", lambda k: cycle(k, 10, 31, 6), True), ("sitting, listening and looking now and then", lambda k: REST[k], False))
if __name__ == "__main__":
    for name, amps, moving in ROWS:
        a = [amps(k) for k in range(3)]
        h = [WH * (OUT_MOVING if moving else OUT_REST)[k] * (EFF_MOVING if moving else EFF_REST)[k] / 5 / a[k] for k in range(3)]
        print(f"{name:46} {a[1]:.2f} A ({a[0]:.2f}-{a[2]:.2f})   {h[1]:4.1f} h ({h[2]:.1f} to {h[0]:.1f})   = {h[1] * 60:.0f} min ({h[2] * 60:.0f} to {h[0] * 60:.0f})")
