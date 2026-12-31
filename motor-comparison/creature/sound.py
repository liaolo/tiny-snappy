"""The little voice: chirps made of plain tones, timed to act.npz. -> voice.wav"""
import wave
import numpy as np
import act
R = 48000; z = np.load(act.HERE / "act.npz"); out = np.zeros(int((len(z["q"]) * act.DT + 1) * R))
# each chirp: start, length, pitch from, pitch to, loudness, wobble
V = dict(snore=[(0, 1.0, 210, 250, .10, 5), (1.25, .9, 240, 170, .08, 5)], huh=[(0, .16, 420, 560, .3, 0), (.2, .2, 560, 470, .25, 0)], eek=[(0, .22, 900, 2100, .5, 0), (.24, .1, 2000, 1700, .35, 0)],
         hm=[(0, .14, 620, 700, .3, 0), (.17, .24, 700, 1080, .32, 0)], hm2=[(0, .12, 700, 640, .3, 0), (.15, .28, 660, 1200, .32, 0)], oo=[(0, .32, 560, 820, .25, 9)], ooh=[(0, .4, 760, 1500, .38, 7)],
         giggle=[(i * .13, .09, 1250 + 90 * (i % 2), 1650 + 90 * (i % 2), .33, 0) for i in range(6)], whee=[(0, .75, 900, 1900, .38, 11), (.8, .3, 1900, 1300, .28, 11)],
         song=[(i * .34, .2, f, f * 1.03, .33, 0) for i, f in enumerate((1047, 1319, 1568, 1319, 1568, 2093))], snip=[(0, .035, 2600, 2300, .22, 0), (.07, .03, 2300, 2500, .16, 0)], love=[(0, .2, 1047, 1175, .3, 6), (.24, .2, 1319, 1400, .3, 6), (.5, .5, 1568, 1760, .32, 6)])
for t0, name in zip(z["when"], z["what"]):
    for a, s, f0, f1, loud, wob in V[str(name)]:
        n = int(s * R); u = np.arange(n) / n; f = f0 * (f1 / f0) ** act.ease(u) * (1 + (.025 * np.sin(2 * np.pi * wob * u * s) if wob else 0)); p = 2 * np.pi * np.cumsum(f) / R
        env = np.minimum(np.minimum(u * s / .012, 1), np.minimum((1 - u) * s / .05, 1)); i = int((t0 + a) * R); w = loud * env * (np.sin(p) + .22 * np.sin(2 * p) + .1 * np.sin(3 * p)); out[i:i + n] += w[:len(out) - i]
for d, g in ((.021, .16), (.047, .1)): k = int(d * R); out[k:] += g * out[:-k]
out = np.tanh(out * .8) * .7
with wave.open(str(act.HERE / "voice.wav"), "wb") as w: w.setnchannels(1); w.setsampwidth(2); w.setframerate(R); w.writeframes((out * 32767).astype("<i2").tobytes())
print("peak", abs(out).max().round(2))
