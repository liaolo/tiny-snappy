"""What an hour costs, by arithmetic from list prices: no request is made."""
from .mind import TURNS
from .providers.claude import PRICES, picture_tokens

FIRST, WORDS, ANSWER = 1900, 90, 220                   # tokens: rules + tools, the text of one turn, one answer (with its thinking)


def an_hour(model, asks, width):
    i, o, w, c = PRICES[model]
    new = WORDS + ANSWER + picture_tokens((width, width * 3 // 4))
    total = 0.0
    for turn in range(TURNS):
        total += (turn and FIRST + turn * new) * c + (FIRST * (turn == 0) + new) * w + ANSWER * o
    return total / TURNS * asks / 1e6


def table(cfg):
    width, cap = cfg["pictures"]["width"], cfg["ai"]["max_dollars_a_day"]
    out = [f"Estimate for {width}-wide pictures ({picture_tokens((width, width * 3 // 4))} tokens each), {FIRST} tokens of rules and tools, "
           f"{WORDS} of text and {ANSWER} of answer per request, a fresh conversation every {TURNS}, list prices of December 2026, no tax:",
           f"{'':28}{'calm, 60 requests/h':>22}{'lively, 300/h':>16}{'the ceiling, 600/h':>20}"]
    for m in PRICES:
        out.append(f"{m:28}" + "".join(f"{'$%.2f' % an_hour(m, n, width):>{k}}" for n, k in ((60, 22), (300, 16), (600, 20))))
    out.append(f"{'NVIDIA free trial':28}{'$0':>22}{'$0':>16}{'$0':>20}")
    out.append(f"The program stops asking at ${cap:.2f} a day.")
    return "\n".join(out)
