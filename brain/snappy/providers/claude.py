"""Claude, optional and paid: pip install anthropic, then ANTHROPIC_API_KEY in your environment or `ant auth login`."""
import base64
import math

from ..config import Problem
from . import GiveUp, Reply, TryLater

# Dollars per million tokens: in, out, written to the cache, read from the cache. Checked in December 2026.
PRICES = {"claude-haiku-5-5": (0.10, 0.50, 0.125, 0.01), "claude-opus-5-6": (4.0, 20.0, 5.0, 0.20)}
MAX_OUT = 1500


def picture_tokens(size):
    return math.ceil(size[0] / 28) * math.ceil(size[1] / 28)


class Claude:
    paid = True

    def __init__(self, ai, client=None):
        self.name = ai["claude_model"]
        if self.name not in PRICES:
            raise Problem(f"No price is known for {self.name}, so the daily limit can't work. Add it to PRICES in brain/snappy/providers/claude.py.")
        try:
            import anthropic
        except ImportError:
            raise Problem("Claude needs one more package: pip install anthropic")
        self.sdk = anthropic
        try:
            self.client = client or anthropic.Anthropic(timeout=ai["timeout_s"], max_retries=0)
        except anthropic.AnthropicError as e:
            raise Problem(f"Claude can't start: {type(e).__name__}. Set ANTHROPIC_API_KEY or run `ant auth login`.")
        self.news = []
        self.known = 0                                 # tokens of the conversation so far

    def choose(self):
        return self.name

    def start(self, system, tools):
        self.system = system
        self.tools = [{"name": t["name"], "description": t["description"], "input_schema": t["parameters"], "strict": True} for t in tools]
        self.messages, self.open_calls, self.known = [], [], 0

    def worst_cost(self, text, size):
        i, o, w, _ = PRICES[self.name]
        new = len(text) + (picture_tokens(size) if size else 0) + (0 if self.known else 6000)      # a letter is at most about a token
        return ((self.known + new) * w + MAX_OUT * o) / 1e6

    def ask(self, text, results=(), jpeg=None, size=None):
        by_id = {i: t for i, t in results if i}
        content = [{"type": "tool_result", "tool_use_id": i, "content": by_id.get(i, "Not done.")} for i in self.open_calls]
        if jpeg:
            content.append({"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": base64.b64encode(jpeg).decode()}})
        content.append({"type": "text", "text": text})
        asked = {"role": "user", "content": content}
        more = {}
        if self.name.startswith("claude-opus"):        # if it declines, another model answers in the same call
            more = {"betas": ["server-side-fallback-2026-07-01"], "fallbacks": "default"}
        api = self.client.beta.messages if more else self.client.messages
        s = self.sdk
        try:
            r = api.create(model=self.name, max_tokens=MAX_OUT, system=self.system, tools=self.tools, messages=[*self.messages, asked],
                           cache_control={"type": "ephemeral"}, output_config={"effort": "low"}, **more)
        except (s.AuthenticationError, s.PermissionDeniedError) as e:
            raise GiveUp(f"Claude refused the key ({type(e).__name__}).")
        except s.NotFoundError:
            raise GiveUp(f"Claude has no model called {self.name}.")
        except s.BadRequestError as e:
            raise GiveUp(f"Claude refused the request: {e.message[:200]}")
        except s.RateLimitError as e:
            after = e.response.headers.get("retry-after", "")
            raise TryLater("Claude says: too many requests", min(600, int(after)) if after.isdigit() else None)
        except s.APITimeoutError:
            raise TryLater("Claude took too long to answer", charged=True)
        except s.APIConnectionError:
            raise TryLater("No connection to Claude", charged=True)
        except s.APIStatusError as e:
            raise TryLater(f"Claude is busy ({e.status_code})")
        except s.AnthropicError as e:
            raise GiveUp(f"Claude can't be asked: {type(e).__name__}. Is a key set?")
        usd, tokens = self._bill(r)
        if r.stop_reason not in ("tool_use", "end_turn"):
            # Cut off, declined or malformed: act on none of it. The turn isn't kept, so the open calls stay open.
            return Reply(usd=usd, tokens=tokens, note=f"No usable answer ({r.stop_reason})")
        self.messages += [asked, {"role": "assistant", "content": r.content}]      # whole and unchanged, as the API wants it
        calls = [(b.id, b.name, b.input) for b in r.content if b.type == "tool_use"]
        self.open_calls = [c[0] for c in calls]
        return Reply(calls, " ".join(b.text for b in r.content if b.type == "text").strip(), usd, tokens)

    def _bill(self, r):
        usd, total = 0.0, {"in": 0, "out": 0, "cache_write": 0, "cache_read": 0}
        for u in getattr(r.usage, "iterations", None) or [r.usage]:
            i, o, w, c = PRICES.get(getattr(u, "model", None) or self.name, PRICES["claude-opus-5-6"])
            n = (u.input_tokens or 0, u.output_tokens or 0, getattr(u, "cache_creation_input_tokens", 0) or 0, getattr(u, "cache_read_input_tokens", 0) or 0)
            usd += (n[0] * i + n[1] * o + n[2] * w + n[3] * c) / 1e6
            for k, v in zip(total, n):
                total[k] += v
        self.known = total["in"] + total["cache_write"] + total["cache_read"] + total["out"]
        return usd, total
