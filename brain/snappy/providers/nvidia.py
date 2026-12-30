"""NVIDIA's hosted models (build.nvidia.com), an OpenAI-style API, spoken to with Python's own HTTP client.
Read "The rules of NVIDIA's free trial" in the README before you use it."""
import base64
import http.client
import json
import re
import socket
import ssl

from ..config import key
from . import GiveUp, Reply, TryLater

HOST, PATH = "integrate.api.nvidia.com", "/v1"
# How each model is told not to think at length first: that costs seconds, and the robot stands still meanwhile.
QUICK = {
    "qwen/qwen4-35b-a3b": {"chat_template_kwargs": {"enable_thinking": False}},
    "nvidia/nemotron-3.5-super-vl-120b-a12b": {"reasoning_effort": "none"},
    "thinkingmachines/inkling-2-mini": {"reasoning_effort": "none"},
}
JSON_RULE = """
You can't call tools directly. Answer with one JSON object and nothing else, like
{"actions": [{"tool": "say", "arguments": {"text": "Hello!"}}, {"tool": "gesture", "arguments": {"name": "wave"}}]}
The tools, with their arguments: """
KEEP = 24                                              # messages of history sent along


class Nvidia:
    paid = False

    def __init__(self, ai, api_key=None, connect=None):
        self._key = api_key or key()
        self.models, self.timeout = list(ai["nvidia_models"]), ai["timeout_s"]
        self.native = ai["nvidia_tools"] != "json"
        self.may_switch = ai["nvidia_tools"] == "auto"
        self.connect = connect or (lambda t: http.client.HTTPSConnection(HOST, timeout=t, context=ssl.create_default_context()))
        self.news = []                                 # sentences for the person
        self.bad_requests = 0
        self.history = []

    @property
    def name(self):
        return self.models[0]

    def _http(self, how, path, body=None, timeout=None):
        """Redirects aren't followed, so the key goes to NVIDIA's address only."""
        c = self.connect(timeout or self.timeout)
        try:
            c.request(how, PATH + path, body=body, headers={"Authorization": "Bearer " + self._key, "Accept": "application/json",
                                                            "Content-Type": "application/json"})
            r = c.getresponse()
            data = r.read(1_000_001)
        except (socket.timeout, TimeoutError):
            raise TryLater("NVIDIA took too long to answer")
        except (OSError, http.client.HTTPException) as e:
            raise TryLater(f"No connection to NVIDIA ({type(e).__name__})")
        finally:
            c.close()
        if r.status in (401, 403):
            raise GiveUp(f"NVIDIA refused the key ({r.status}). Check it, and that your account may use {self.name}.")
        if r.status == 429 or r.status >= 500 or r.status == 408:
            after = r.headers.get("Retry-After", "")
            raise TryLater("NVIDIA says: too many requests" if r.status == 429 else f"NVIDIA is busy ({r.status})",
                           min(600, int(after)) if after.isdigit() else None)
        try:
            return r.status, json.loads(data) if len(data) <= 1_000_000 else None
        except ValueError:
            return r.status, None

    def choose(self):
        """Which of the wished models is still offered? Asked once, at the start."""
        status, d = self._http("GET", "/models", timeout=15)
        try:
            offered = {m["id"] for m in d["data"]}
        except (TypeError, KeyError):
            raise TryLater(f"NVIDIA's list of models can't be read ({status})")
        while self.models and self.models[0] not in offered:
            self.news.append(f"{self.models.pop(0)} is no longer offered by NVIDIA.")
        if not self.models:
            raise GiveUp("None of the models in config.toml is offered any more. Pick one that takes images and tools on build.nvidia.com.")
        return self.name

    def start(self, system, tools):
        self.system, self.tools, self.history = system, tools, []

    def worst_cost(self, text, size):
        return 0.0

    def _messages(self, content):
        system = self.system
        if not self.native:
            system += JSON_RULE + json.dumps([{"tool": t["name"], "about": t["description"], "arguments": t["parameters"]["properties"]}
                                              for t in self.tools], ensure_ascii=False)
        return [{"role": "system", "content": system}, *self.history, {"role": "user", "content": content}]

    def ask(self, text, results=(), jpeg=None, size=None):
        # One picture per request: only the newest one goes out, and older turns keep their words.
        self._add_results(results)
        content = [{"type": "text", "text": text}]
        if jpeg:
            content.append({"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + base64.b64encode(jpeg).decode()}})
        for _ in range(2 + len(self.models)):
            body = {"model": self.name, "messages": self._messages(content), "max_tokens": 400, "temperature": 0.4, "stream": False,
                    **QUICK.get(self.name, {})}
            if self.native:
                body |= {"tools": [{"type": "function", "function": t} for t in self.tools], "tool_choice": "auto"}
            status, d = self._http("POST", "/chat/completions", json.dumps(body))
            if status in (404, 410):
                self.news.append(f"NVIDIA no longer runs {self.models.pop(0)}." + (f" Going on with {self.models[0]}." if self.models else ""))
                if not self.models:
                    raise GiveUp("None of the models in config.toml works any more.")
                continue
            if status in (400, 422) and self.native and self.may_switch:
                self.native = self.may_switch = False
                self.history = []
                self.news.append(f"{self.name} did not accept tool calls; asking it for JSON instead.")
                continue
            break
        if status != 200:
            self.bad_requests += 1
            if self.bad_requests >= 3:
                raise GiveUp(f"NVIDIA refuses the requests ({status}).")
            return Reply(note=f"NVIDIA did not accept the request ({status})")
        self.bad_requests = 0
        return self._read(d, text + (" [picture]" if jpeg else ""))

    def _read(self, d, said):
        try:
            m = d["choices"][0]["message"]
            text = m.get("content") or ""
            raw = m.get("tool_calls") or []
            text = re.sub(r"<think>.*?(</think>|$)", "", text if isinstance(text, str) else "", flags=re.S).strip()
            u = d.get("usage") or {}
            tokens = {"in": int(u.get("prompt_tokens") or 0), "out": int(u.get("completion_tokens") or 0)}
        except (TypeError, KeyError, IndexError, AttributeError, ValueError):
            return Reply(note="The answer could not be read")
        calls = []
        if self.native:
            for i, t in enumerate(raw[:8] if isinstance(raw, list) else []):
                try:
                    calls.append((f"call{len(self.history)}x{i}", t["function"]["name"], json.loads(t["function"]["arguments"])))
                except (TypeError, KeyError, ValueError):
                    calls.append((None, None, None))   # counted as nonsense by tools.pick
        else:
            found = re.search(r"\{.*\}", text, flags=re.S)
            try:
                for a in json.loads(found[0])["actions"][:8]:
                    calls.append((None, a["tool"], a["arguments"]))
            except (TypeError, KeyError, ValueError):
                pass
        self.history.append({"role": "user", "content": said})
        if self.native:
            ok = [c for c in calls if c[0] and isinstance(c[1], str) and isinstance(c[2], dict)]
            m = {"role": "assistant", "content": text or ("" if ok else "(nothing)")}
            if ok:
                m["tool_calls"] = [{"id": i, "type": "function", "function": {"name": n, "arguments": json.dumps(a)}} for i, n, a in ok]
            self.history.append(m)
            self.open_calls = [c[0] for c in ok]
        else:
            self.history.append({"role": "assistant", "content": text or "(nothing)"})
            self.open_calls = []
            text = "" if calls else text
        while len(self.history) > KEEP or (self.history and self.history[0]["role"] != "user"):
            self.history.pop(0)
        return Reply(calls, text, 0.0, tokens)

    open_calls = ()

    def _add_results(self, results):
        by_id = {i: t for i, t in results if i}
        for i in self.open_calls:                      # every call gets an answer, or the next request is refused
            self.history.append({"role": "tool", "tool_call_id": i, "content": by_id.get(i, "Not done.")})
        loose = [t for i, t in results if not i]
        if loose and not self.native:
            self.history.append({"role": "user", "content": "What happened: " + " ".join(loose)})
        self.open_calls = ()
