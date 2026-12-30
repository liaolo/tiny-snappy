"""Text to speech with the Mac's own voices, on this computer. To use something else (for example Piper on a Raspberry Pi),
give another class the same say() method."""
import shutil
import subprocess
import tempfile
import wave
from pathlib import Path


class MacVoice:
    def __init__(self, voices):
        self.voices = voices
        self.works = shutil.which("say") is not None
        if self.works:
            have = subprocess.run(["say", "-v", "?"], capture_output=True, text=True).stdout
            self.missing = [v for v in voices.values() if not any(l.startswith(v) for l in have.splitlines())]
        else:
            self.missing = list(voices.values())

    def say(self, text):
        """16 kHz 16 bit sound, or nothing if there is no voice."""
        if not self.works:
            return b""
        voice = self.voices.get("he" if any("\u0590" <= c <= "\u05ff" for c in text) else "en")
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "say.wav"
            cmd = ["say", "-o", str(f), "--data-format=LEI16@16000", "-f", "-"]
            if voice and voice not in self.missing:
                cmd += ["-v", voice]
            # through standard input, so words can never be read as options; [[ ]] are commands to the Mac's voice
            subprocess.run(cmd, input=text.replace("[[", " ").replace("]]", " "), text=True, timeout=20, capture_output=True)
            if not f.exists():
                return b""
            with wave.open(str(f)) as w:
                return w.readframes(w.getnframes())
