"""The robot, over plain HTTP on the home network. Nothing here goes to the internet. One board answers at two ports: its movements at
80, its camera, microphone and speaker at 83. (The older build has a second board for these.)"""
import http.client
import json
import socket
import threading
import time
from urllib.parse import urlencode


class Lost(Exception):
    """A board didn't answer."""


class Refused(Exception):
    """The body said no: a person is in charge, or it can't do this now."""


AWAKE_S = 12                                                   # after a movement it stands ready this long, for the next look and the next answer


class Board:
    def __init__(self, address):
        self.host, _, port = address.partition(":")
        self.port = int(port or 80)
        self._ip = None

    def ip(self):
        if not self._ip:                                       # .local names are slow to look up: once is enough
            try:
                self._ip = socket.getaddrinfo(self.host, self.port, socket.AF_INET, socket.SOCK_STREAM)[0][4][0]
            except OSError:
                raise Lost(f"{self.host} is not on this network")
        return self._ip

    def ask(self, how, path, body=None, timeout=1.5, port=None):
        c = http.client.HTTPConnection(self.ip(), port or self.port, timeout=timeout)
        try:
            c.request(how, path, body=body, headers={"Connection": "close"})
            r = c.getresponse()
            return r.status, r.headers, r.read(2_000_000)
        except (OSError, http.client.HTTPException) as e:
            self._ip = None                                    # its address may have changed
            raise Lost(f"{self.host} does not answer ({type(e).__name__})")
        finally:
            c.close()


class Body:
    """Moves the robot. stop_now() may be called from any thread at any time and wins over everything."""
    def __init__(self, address):
        self.board = Board(address)
        self.lock = threading.Lock()
        self.stops = 0                                         # goes up with every stop: older plans are then void
        self.state = {}
        self.seen = 0.0
        self.mic = self.listening = False
        self.alive_until = 0.0                                 # the main loop promises to be alive until then
        self.awake_until = 0.0                                 # until then it stays ready for the next movement; afterwards it may sit down and rest
        self.refusing = False                                  # a person's stop that the robot has not confirmed yet
        self._stopping = 0
        self._run = False

    def _post(self, path, **args):
        code, _, data = self.board.ask("POST", path + "?" + urlencode(args), timeout=1.2)
        if code == 423:
            raise Refused("A person is in charge of the robot now. Wait.")
        if code != 200:
            raise Refused(f"The robot can't do that ({code}).")
        return self._news(data)

    def _news(self, data):
        try:
            state = json.loads(data)
        except ValueError:
            state = None
        if not isinstance(state, dict):
            raise Lost("The robot answered nonsense")
        self.state, self.seen = state, time.monotonic()
        return state

    def beat(self):
        return self._post("/api/brain", mic=int(self.mic), listen=int(self.listening))

    def look(self):
        """Asks how it is, without a sign of life: for a robot that has nothing to do."""
        code, _, data = self.board.ask("GET", "/api/status", timeout=1.2)
        if code != 200:
            raise Lost(f"The robot answered {code}")
        return self._news(data)

    def stay_awake(self):
        self.awake_until = time.monotonic() + AWAKE_S

    def _check(self, stops):
        if stops != self.stops or self.refusing:
            raise Refused("Stopped by the person.")
        self.stay_awake()

    def move(self, cmd, ms, stops):
        with self.lock:
            self._check(stops)
            return self._post("/api/brain", cmd=cmd, ms=ms, mic=int(self.mic), listen=int(self.listening))

    def order(self, cmd, stops, **amount):
        """12 servos: a movement with an amount, which ends by itself: turn deg=, go mm=, line x=, dock, leave."""
        with self.lock:
            self._check(stops)
            return self._post("/api/brain", cmd=cmd, mic=int(self.mic), listen=int(self.listening), **amount)

    def told(self, x, y, heading, learn):
        """12 servos: where it stands in the dock's frame (mm, degrees), seen in pictures taken while it stood still."""
        return self._post("/api/brain", x=round(x, 1), y=round(y, 1), heading=round(heading, 2), learn=int(learn), mic=int(self.mic), listen=int(self.listening))

    def mood(self, name):
        return self._post("/api/brain", face=name, mic=int(self.mic), listen=int(self.listening))

    def allow(self, on):
        if on:                                                 # only a person's r gets here: it ends a stop that is still on its way
            self.refusing = False
        return self._post("/api/ai", allow=int(on))

    def halt(self):
        """The program's own stop: the AI may go on later."""
        return self._post("/api/brain", cmd="stop", mic=int(self.mic), listen=int(self.listening))

    def stop_now(self):
        """The person's stop. The AI is off until the person allows it again. Said twice, so that a movement that was
        already on its way is stopped too. If the robot can't be reached, _beats() goes on until it has heard it."""
        self.stops += 1
        self.refusing = True
        self._stopping += 1
        mine = self.stops
        def send():
            heard = False
            try:
                for pause in (0, 0.15, 0.5):
                    time.sleep(pause)
                    if mine == self.stops and not self.refusing:       # the person allowed it again meanwhile
                        return
                    try:
                        self.allow(False)
                        heard = True
                    except (Lost, Refused):
                        heard = False
                if heard and mine == self.stops:
                    self.refusing = False
            finally:
                self._stopping -= 1
        t = threading.Thread(target=send)
        t.start()
        return t

    def start(self):
        self._run = True
        threading.Thread(target=self._beats, daemon=True).start()

    def close(self):
        self._run = False

    def _beats(self):
        # If the main loop hangs, the beats end and the body stops by itself.
        # Every beat also tells the robot "don't sit down yet". So they are only sent while it moves or soon may; otherwise it is just asked how it is,
        # and by its own rules it sits down and switches its servos off.
        signs = None
        while self._run:
            now = time.monotonic()
            try:
                if self.refusing and not self._stopping:       # a stop that never got there: again and again, whatever the main loop does
                    self.allow(False)
                    self.refusing = False
                elif now < self.alive_until:
                    new = (self.mic, self.listening)
                    if self.state.get("busy") or now < self.awake_until or new != signs:
                        self.beat()
                        signs = new
                    else:
                        self.look()
            except (Lost, Refused):
                pass
            time.sleep(0.25 if self.state.get("busy") or self.state.get("servos", True) else 0.5)      # less radio while it only sits

    def lost(self):
        return time.monotonic() - self.seen > 3


class Head:
    """Camera, microphone, speaker."""
    def __init__(self, address, mic_port=81, speak_port=82):
        self.board, self.mic_port, self.speak_port = Board(address), mic_port, speak_port

    def status(self):
        return json.loads(self.board.ask("GET", "/status")[2])

    def frame(self, big=False):
        """big: 1600 x 1200, only from the robot with 12 servos."""
        code, h, data = self.board.ask("GET", "/frame?big=1" if big else "/frame", timeout=8 if big else 3)
        if code != 200 or not data.startswith(b"\xff\xd8"):
            raise Lost("The camera sent no picture")
        turn = h.get("X-Rotate", "0")
        return data, int(turn) if turn in ("0", "90", "180", "270") else 0

    def listen(self, keep_on):
        """Yields 16 kHz 16 bit sound for as long as keep_on() is true."""
        c = http.client.HTTPConnection(self.board.ip(), self.mic_port, timeout=3)
        try:
            c.request("GET", "/mic")
            r = c.getresponse()
            if r.status != 200:
                raise Lost("The head board has no microphone")
            while keep_on():
                data = r.read(1024)
                if len(data) < 1024:
                    raise Lost("The microphone went away")
                yield data
        except (OSError, http.client.HTTPException) as e:
            raise Lost(f"The microphone went away ({type(e).__name__})")
        finally:
            c.close()

    def speak(self, pcm):
        """Plays it, and comes back when it is over."""
        code = self.board.ask("POST", "/speak", body=pcm, timeout=len(pcm) / 32000 + 5, port=self.speak_port)[0]
        if code != 200:
            raise Lost(f"The speaker did not play it ({code})")

    def hush(self):
        try:
            self.board.ask("POST", "/hush")
        except Lost:
            pass


def boards(robot):
    """From [robot] in config.toml."""
    if robot.get("head"):                                      # two boards
        return Body(robot.get("body") or robot["address"]), Head(robot["head"])
    return Body(robot["address"]), Head(robot["address"] + ":83", 83, 83)
