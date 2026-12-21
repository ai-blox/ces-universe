"""hunt: shoot the balls with finger guns (motors + DMX bulbs).

Rule effect "hunt" (motors) + bulb effect "hunt" (a bulb rule with "during": <the rule>); it plays
while its condition holds (finger_gun, detectors.py). The bridge calls update() every tick and passes
the result to both effects as ctx["hunt"].

    start   every ball rises to `height`, every bulb a colour of the rainbow (by angle, slowly turning)
    aim     the ball a gun points at is lit white (direction = hand left / right of the body,
            ring = hand height: aim_low -> inner ring, aim_high -> outer ring)
    shot    the recoil flick (ctx gun shots): every shot brings one ball down (red): the aimed one, or
            if it is already down the still-up ball closest to the aim; it comes back up with its
            colour after back_s; when every ball is down, they all come back
Parameters: the rule's params (config.json "hunt"), see DEFAULTS.
"""
import math

DEFAULTS = {
    "height": 0.8, "down": 0.0, "aim_low": 0.12, "aim_high": 0.35, "back_s": 8.0,
    "spin_s": 20.0, "aim": [255, 255, 255], "hit": [255, 0, 0], "ring_cost_deg": 30.0,
}


def _adist(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def _hue(h):
    """Fully saturated colour for hue h (0..1)."""
    h6 = (h % 1.0) * 6.0
    x = 1 - abs(h6 % 2 - 1)
    r, g, b = [(1, x, 0), (x, 1, 0), (0, 1, x), (0, x, 1), (x, 0, 1), (1, 0, x)][int(h6) % 6]
    return (int(r * 255), int(g * 255), int(b * 255))


class Hunt:
    def __init__(self, places, params, log=print):
        self.p = dict(DEFAULTS, **(params or {}))
        self.log = log
        self.places = places
        radii = sorted({m["radius_mm"] for m in places})
        self.rings = [[m for m in places if m["radius_mm"] == r] for r in radii]   # inner -> outer
        self.state = {"heights": {}, "colors": {}}

    def start(self, now, ctx):
        self.t0 = now
        self.down = {}                     # place -> time it was shot
        self.hits = 0
        self.seen = {s: (g or {}).get("shots", 0) for s, g in (ctx.get("gun") or {}).items()}
        self.log("HUNT start")

    def aim_ring(self, aim):
        lo, hi = self.p["aim_low"], self.p["aim_high"]
        u = min(max((aim["height"] - lo) / max(hi - lo, 1e-6), 0.0), 1.0)
        return round(u * (len(self.rings) - 1))

    def aimed(self, aim):
        """The ball a gun aim {"angle", "height"} points at."""
        ring = self.rings[self.aim_ring(aim)]
        return min(ring, key=lambda m: _adist(m["angle_deg"], aim["angle"]))["id"]

    def target(self, aim):
        """The ball a shot brings down: the aimed one, or if it is already down the still-up ball
        closest to the aim (angle, plus ring_cost_deg per ring away). None if all are down."""
        ri = self.aim_ring(aim)
        up = [(i, m) for i, ring in enumerate(self.rings) for m in ring if m["id"] not in self.down]
        if not up:
            return None
        return min(up, key=lambda im: _adist(im[1]["angle_deg"], aim["angle"])
                   + self.p["ring_cost_deg"] * abs(im[0] - ri))[1]["id"]

    def update(self, now, ctx):
        p = self.p
        guns = ctx.get("gun") or {}
        for side, g in guns.items():
            n = (g or {}).get("shots", 0)
            if n > self.seen.get(side, 0) and g.get("shot_aim"):
                place = self.target(g["shot_aim"])
                if place is not None:
                    self.down[place] = now
                    self.hits += 1
                    self.log(f"HUNT {side} hand shot {place} ({self.hits})")
            self.seen[side] = max(n, self.seen.get(side, 0))
        self.down = {pl: t for pl, t in self.down.items() if now - t < p["back_s"]}
        if len(self.down) >= len(self.places):        # all shot: everyone back up
            self.down = {}
        aims = {self.aimed(g["aim"]) for g in guns.values() if g and g.get("armed") and g.get("aim")}
        spin = (now - self.t0) / p["spin_s"]
        heights, colors = {}, {}
        for m in self.places:
            pl = m["id"]
            if pl in self.down:
                heights[pl], colors[pl] = p["down"], tuple(p["hit"])
            else:
                heights[pl] = p["height"]
                colors[pl] = tuple(p["aim"]) if pl in aims else _hue(m["angle_deg"] / 360.0 + spin)
        self.state = {"heights": heights, "colors": colors, "score": self.hits, "down": len(self.down)}
        return self.state


def hunt(m, t, ctx, p):
    """Motor effect: the height the game wants for this ball (bridge.py runs the game)."""
    st = ctx.get("hunt") or {}
    return st.get("heights", {}).get(m["id"], p.get("height", DEFAULTS["height"]))


def hunt_bulbs(places, ctx, active, p):
    """Bulb effect: the game's colours (a bulb rule with "during": the hunt rule)."""
    st = ctx.get("hunt") or {}
    return dict(st.get("colors", {})), {"hunt": {k: st.get(k) for k in ("score", "down")}}
