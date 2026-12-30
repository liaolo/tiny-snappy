"""Speech to text with Whisper, on this computer. The first start downloads the model once; after that it needs no internet.
To use something else, give another class the same hear() method."""
import os

import numpy as np

from ..config import HERE


class Whisper:
    def __init__(self, model, languages, hints):
        from faster_whisper import WhisperModel
        def load(name, **how):
            try:
                return WhisperModel(name, download_root=str(HERE / "models"), local_files_only=True, **how)
            except Exception:                                  # not here yet
                print(f"Getting the speech model {name} (once, up to 1.6 GB)...", flush=True)
                return WhisperModel(name, download_root=str(HERE / "models"), **how)
        self.languages, self.hint = languages, " ".join(hints)
        try:                                                   # a Mac's graphics chip: half a second a sentence
            self.m = load(model, device="mps", compute_type="float16")
            self.hear(np.random.default_rng(0).normal(0, 900, 16000).astype(np.int16).tobytes())       # the first one is slow
        except Exception:
            if model.startswith("large"):
                print(f"No fast chip for {model} here: using the model small, which is weaker in Hebrew.")
                model = "small"
            self.m = load(model, device="cpu", compute_type="int8", cpu_threads=min(8, os.cpu_count() or 4))

    def hear(self, pcm):
        """(words, language); no words if it was only noise."""
        a = np.frombuffer(pcm, np.int16).astype(np.float32) / 32768
        _, _, every = self.m.detect_language(a)
        chance = dict(every)
        lang = max(self.languages, key=lambda k: chance.get(k, 0))
        parts, _ = self.m.transcribe(a, language=lang, beam_size=1, without_timestamps=True, condition_on_previous_text=False, vad_filter=True, hotwords=self.hint)
        return " ".join(p.text.strip() for p in parts if p.no_speech_prob < 0.7).strip(), lang
