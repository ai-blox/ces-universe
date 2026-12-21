"""hand_play: the balls and bulbs play with the person's hands (motors + DMX bulbs).

Made from the recording 20261221-140914-random_hand_movements (one hand up, arms spread, waving,
both hands up, hands together). Rule effect "hand_play" + bulb effect "hand_play" (a bulb rule with
"during": <the rule>); the bridge runs it like a game (effects.GAMES): update() every tick, the
result is ctx["hand_play"] for both effects.

    each hand   a bump of raised balls where the hand points (direction = the hand left / right of
                the body, ctx hands[side]["aim"]): higher hand = higher bump, strongest on the ring
                that matches the height (low -> inner, high -> outer); arm spread out to the side =
                wider bump. Colours: left hand warm (magenta -> orange -> yellow as it rises), right
                hand cool (blue -> cyan -> green)
    trails      a fast hand (speed >= spark_speed torso lengths/s) throws sparks: they run around
                the rings in the direction the hand moved, raising the balls they pass, in colours
                that shift with the speed, and fade out in spark_life_s
    both up     both hands high (>= both_up): everything rises and turns into a rotating rainbow
    together    hands brought together (wrists closer than together_torso torso lengths, both at
                least together_min_h high, so not hands resting at the hip): a burst of a new colour ripples out from the centre
    background  the other bulbs drift slowly through dim blue / purple / teal
Parameters: the rule's params (config.json), see DEFAULTS.
"""
import math
import random

DEFAULTS = {
    "base": 0.1, "low": 0.1, "high": 0.75, "min_amp": 0.25, "width_deg": 25.0, "spread_deg": 60.0,
    "spark_speed": 1.8, "spark_life_s": 1.6, "spark_deg_s": 160.0, "max_sparks": 24,
    "both_up": 0.5, "together_torso": 0.45, "together_min_h": 0.15, "burst_s": 1.6, "bg_period_s": 30.0, "bg_level": 0.22,
}

WARM = [(255, 0, 140), (255, 90, 0), (255, 220, 0)]       # left hand, low -> high
COOL = [(40, 0, 255), (0, 200, 255), (0, 255, 90)]        # right hand, low -> high
BG = [(0, 0, 255), (120, 0, 255), (0, 160, 160), (0, 60, 255)]


def _adist(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def _clamp(v, lo=0.0, hi=1.0):
    return max(lo, min(hi, v))


def _grad(stops, u):
    u = _clamp(u) * (len(stops) - 1)
    i = min(int(u), len(stops) - 2)
    f = u - i
    return tuple(a + (b - a) * f for a, b in zip(stops[i], stops[i + 1]))


def _hue(h):
    h6 = (h % 1.0) * 6.0
    x = 1 - abs(h6 % 2 - 1)
    r, g, b = [(1, x, 0), (x, 1, 0), (0, 1, x), (0, x, 1), (x, 0, 1), (1, 0, x)][int(h6) % 6]
    return (r * 255, g * 255, b * 255)


def _over(base, col, k):
    """Paint col over base with strength k (0..1)."""
    k = _clamp(k)
    return tuple(a + (b - a) * k for a, b in zip(base, col))


class HandPlay:
    def __init__(self, places, params, log=print, seed=None):
        self.p = dict(DEFAULTS, **(params or {}))
        self.log = log
        self.places = places
        radii = sorted({m["radius_mm"] for m in places})
        self.ring_u = {m["id"]: radii.index(m["radius_mm"]) / max(len(radii) - 1, 1) for m in places}
        self.r_norm = {m["id"]: m["radius_mm"] / max(radii) for m in places}
        self.rng = random.Random(seed)
        self.state = {"heights": {}, "colors": {}}

    def start(self, now, ctx):
        self.t0, self.last = now, now
        self.sparks = []                 # {angle, ring_u, dir, t, color, k}
        self.bursts = []                 # (t, color)
        self.together = False
        self.spark_t = {}                # side -> last spark time
        self.n_sparks = self.n_bursts = 0
        self.log("HAND PLAY start")

    # ---- per tick -------------------------------------------------------------------------------
    def update(self, now, ctx):
        p = self.p
        hands = {s: h for s, h in (ctx.get("hands") or {}).items() if h}
        # hand bumps
        bumps = []
        for side, h in hands.items():
            u = _clamp((h["height"] - p["low"]) / max(p["high"] - p["low"], 1e-6))
            if u <= 0.0:
                continue
            amp = p["min_amp"] + (1.0 - p["min_amp"]) * u
            width = p["width_deg"] + p["spread_deg"] * _clamp(h.get("reach", 0.0) / 0.8)
            col = _grad(WARM if side == "left" else COOL, u)
            bumps.append((h.get("aim", h["angle"]), u, amp, width, col))
            # sparks from fast hands
            if h.get("speed", 0.0) >= p["spark_speed"] and now - self.spark_t.get(side, 0.0) >= 0.08:
                self.spark_t[side] = now
                k = _clamp((h["speed"] - p["spark_speed"]) / 4.0, 0.3, 1.0)
                hue_shift = 0.15 * k + self.rng.uniform(-0.05, 0.05)
                base_hue = 0.85 if side == "left" else 0.5
                self.sparks.append({"angle": h.get("aim", h["angle"]), "ring_u": u,
                                    "dir": 1 if h.get("vx", 0.0) >= 0 else -1, "t": now,
                                    "color": _hue(base_hue + hue_shift + 0.3 * k), "k": k})
                self.n_sparks += 1
        self.sparks = [s for s in self.sparks if now - s["t"] < p["spark_life_s"]][-p["max_sparks"]:]
        # both hands high
        both_up = len(hands) == 2 and min(h["height"] for h in hands.values()) >= p["both_up"]
        # hands together -> burst (edge)
        apart = ctx.get("hands_apart")
        tog = (apart is not None and apart <= p["together_torso"] and len(hands) == 2
               and min(h["height"] for h in hands.values()) >= p["together_min_h"])
        if tog and not self.together:
            self.bursts.append((now, _hue(self.rng.random())))
            self.n_bursts += 1
            self.log("HAND PLAY hands together: burst")
        self.together = tog
        self.bursts = [b for b in self.bursts if now - b[0] < p["burst_s"]]

        t = now - self.t0
        heights, colors = {}, {}
        bg_u = (t / p["bg_period_s"]) % 1.0
        for m in self.places:
            pl, ru = m["id"], self.ring_u[m["id"]]
            h = p["base"] + 0.04 * math.sin(2 * math.pi * (t / 6.0 + m["angle_deg"] / 360.0))
            bg = _grad(BG + [BG[0]], (bg_u + m["angle_deg"] / 720.0) % 1.0)
            c = tuple(v * p["bg_level"] for v in bg)
            if both_up:                                                  # rainbow, all up
                h = max(h, 0.75 + 0.15 * math.sin(2 * math.pi * (t / 2.0 + m["angle_deg"] / 360.0)))
                c = _hue(m["angle_deg"] / 360.0 + t * 0.25)
            for ang, u, amp, width, col in bumps:
                k = math.exp(-((_adist(m["angle_deg"], ang) / width) ** 2))
                k *= 0.45 + 0.55 * math.exp(-((ru - u) ** 2) / 0.18)    # strongest on the matching ring
                h = max(h, p["base"] + (amp - p["base"]) * k)
                c = _over(c, col, 1.4 * k)
            for s in self.sparks:
                age = now - s["t"]
                life = 1.0 - age / p["spark_life_s"]
                ang = s["angle"] + s["dir"] * p["spark_deg_s"] * (0.5 + s["k"]) * age
                k = math.exp(-((_adist(m["angle_deg"], ang) / 18.0) ** 2)) \
                    * math.exp(-((ru - s["ring_u"]) ** 2) / 0.12) * life
                if k > 0.02:
                    h = max(h, p["base"] + 0.6 * s["k"] * k)
                    c = _over(c, s["color"], 1.6 * k)
            for bt, bcol in self.bursts:                                 # ring of colour going out
                front = (now - bt) / p["burst_s"] * 1.3
                k = math.exp(-((self.r_norm[pl] - front) ** 2) / 0.03)
                h = max(h, p["base"] + 0.7 * k)
                c = _over(c, bcol, 1.5 * k)
            heights[pl] = _clamp(h)
            colors[pl] = tuple(int(round(_clamp(v, 0, 255))) for v in c)
        self.state = {"heights": heights, "colors": colors, "sparks": len(self.sparks),
                      "both_up": both_up, "together": tog, "n_sparks": self.n_sparks, "n_bursts": self.n_bursts}
        return self.state


def hand_play(m, t, ctx, p):
    """Motor effect: the height the hand play wants for this ball (bridge.py runs it)."""
    st = ctx.get("hand_play") or {}
    return st.get("heights", {}).get(m["id"], p.get("base", DEFAULTS["base"]))


def hand_play_bulbs(places, ctx, active, p):
    """Bulb effect: the hand play colours (a bulb rule with "during": the hand play rule)."""
    st = ctx.get("hand_play") or {}
    return dict(st.get("colors", {})), {}
