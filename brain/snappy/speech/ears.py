"""Cuts the microphone's sound into sentences and decides which ones are meant for the robot. Sound is held in memory only."""
import collections
import queue
import threading
import time
import unicodedata

import numpy as np

from ..robot import Lost

BLOCK_S = 512 / 16000


class Cutter:
    """Sound louder than the room's own noise, until 0.6 s of quiet."""
    def __init__(self, longest_s=12):
        self.noise, self.before = 150.0, collections.deque(maxlen=10)
        self.part, self.quiet, self.longest = [], 0.0, longest_s

    def add(self, block):
        """A finished sentence, or None."""
        a = np.frombuffer(block, np.int16).astype(np.float32)
        loud = float(np.sqrt(np.mean((a - a.mean()) ** 2)))
        speech = loud > max(250.0, self.noise * 3)
        if not speech:
            self.noise += (loud - self.noise) * 0.03
        elif self.part:
            self.noise *= 1.002                                # a steady hum becomes "noise" after a while
        if not self.part:
            self.before.append(block)
            if speech:
                self.part, self.quiet = list(self.before), 0.0
                self.before.clear()
            return None
        self.part.append(block)
        self.quiet = 0.0 if speech else self.quiet + BLOCK_S
        if self.quiet < 0.6 and len(self.part) * BLOCK_S < self.longest:
            return None
        out, self.part = b"".join(self.part), []
        return out if len(out) / 32000 - self.quiet > 0.45 else None      # shorter than that is a click


def words(text):
    """Lower case, without punctuation and Hebrew vowel marks."""
    text = unicodedata.normalize("NFD", text.lower())
    return "".join(c if c.isalnum() else " " for c in text if unicodedata.category(c) != "Mn").split()


class Ears:
    """on_stop() is called at once for a stop word; on_said(text, language) for a sentence meant for the robot."""
    def __init__(self, head, stt, cfg, on_stop, on_said, clock=time.monotonic):
        self.head, self.stt, self.on_stop, self.on_said, self.clock = head, stt, on_stop, on_said, clock
        self.names = {w for n in cfg["names"] for w in words(n)}
        self.stops = {w for n in cfg["stop_words"] for w in words(n)}
        self.keep = cfg["keep_talking_s"]
        self.on = True
        self.until = 0.0                                       # until then no name is needed
        self.own_words, self.talking, self.quiet_at = set(), False, 0.0
        self.moving = lambda: False
        self.connected = False
        self.jobs = queue.Queue(maxsize=4)
        self._run = False

    def hot(self):
        return self.on and self.clock() < self.until

    def push_to_talk(self):
        self.until = self.clock() + 10

    def speaking(self, text):
        self.own_words, self.talking = set(words(text)), True

    def silent(self):
        self.talking, self.quiet_at = False, self.clock() + 0.5

    def judge(self, text, lang, own, moved):
        """own: the robot was talking meanwhile. moved: its servos were whirring."""
        w = words(text)
        if self.stops & set(w) and not (own and self.stops & self.own_words):
            self.on_stop()
            return "stop"
        if own or not w:
            return "ignored"
        called = bool(self.names & set(w))
        if moved and not called:
            return "ignored"
        if called or self.hot():
            self.until = self.clock() + self.keep
            self.on_said(text, lang)
            return "said"
        return "ignored"

    def start(self):
        self._run = True
        threading.Thread(target=self._listen, daemon=True).start()
        threading.Thread(target=self._understand, daemon=True).start()

    def close(self):
        self._run = False

    def _listen(self):
        while self._run:
            if not self.on:
                self.connected = False
                time.sleep(0.1)
                continue
            cut, own, moved = Cutter(), False, False
            try:
                for block in self.head.listen(lambda: self._run and self.on):
                    self.connected = True
                    done = cut.add(block)
                    own |= self.talking or self.clock() < self.quiet_at
                    moved |= self.moving()
                    if done:
                        try:
                            self.jobs.put_nowait((done, own, moved))
                        except queue.Full:
                            pass
                    if not cut.part:
                        own = moved = False
            except Lost:
                self.connected = False
                time.sleep(2)

    def _understand(self):
        while self._run:
            try:
                pcm, own, moved = self.jobs.get(timeout=0.3)
            except queue.Empty:
                continue
            try:
                text, lang = self.stt.hear(pcm)
            except Exception as e:                             # a broken recogniser must not end the program
                print(f"\nCould not understand that ({type(e).__name__})")
                continue
            if self.on:
                self.judge(text, lang, own, moved)
