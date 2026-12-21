"""Motion patterns. Each effect gives, for one motor at time t (s since the effect started), a
height as a fraction 0..1 of that motor's range (0 = min_length_mm, 1 = max_length_mm).

    effect(m, t, ctx, p) -> float
m: motor dict from motors.json (layer, angle_deg, radius_mm, ...), with m["r_norm"] = radius / max radius.
ctx: detector values (person_angle, hands, active conditions, ...). p: params from the config rule.
"""
import math


def level(m, t, ctx, p):
    """Every sphere at the same height. p: level (0..1)."""
    return p.get("level", 0.0)


def breathe(m, t, ctx, p):
    """Slow up/down of the whole surface. p: base, amp, period_s."""
    return p.get("base", 0.15) + p.get("amp", 0.1) * math.sin(2 * math.pi * t / p.get("period_s", 6.0))


def wave(m, t, ctx, p):
    """Wave travelling around the rings. p: period_s, turns (waves per turn), amp."""
    a = math.radians(m["angle_deg"]) * p.get("turns", 1)
    ph = 2 * math.pi * t / p.get("period_s", 3.0) - a - m["layer"] * p.get("layer_phase", 0.6)
    return 0.5 + p.get("amp", 0.5) * math.sin(ph)


def ripple(m, t, ctx, p):
    """Rings of height spreading from the centre outward. p: period_s, width, amp."""
    front = (t / p.get("period_s", 2.0)) % 1.4 - 0.2
    return p.get("base", 0.1) + p.get("amp", 0.9) * math.exp(-((m["r_norm"] - front) ** 2) / (2 * p.get("width", 0.15) ** 2))


def _bump(m, angle, width_deg):
    d = abs((m["angle_deg"] - angle + 180) % 360 - 180)
    return math.exp(-((d / width_deg) ** 2)) * (0.4 + 0.6 * m["r_norm"])


def follow(m, t, ctx, p):
    """Low bump of raised spheres pointing toward the person. p: width_deg, base, amp."""
    a0 = ctx.get("person_angle")
    if a0 is None:
        return p.get("base", 0.05)
    return p.get("base", 0.05) + p.get("amp", 0.3) * _bump(m, a0, p.get("width_deg", 45.0))


def follow_hands(m, t, ctx, p):
    """One bump per lifted hand (left and/or right): direction from the hand's left/right position
    in the image, bump height from the hand's height (ctx hands[side]["height"], 0..1).
    Only hands whose <side>_hand_up condition is on count. p: width_deg, base, amp."""
    v = 0.0
    for side, hand in (ctx.get("hands") or {}).items():
        if hand is None or f"{side}_hand_up" not in ctx.get("active", ()):
            continue
        v = max(v, p.get("amp", 0.95) * hand["height"] * _bump(m, hand["angle"], p.get("width_deg", 35.0)))
    return p.get("base", 0.05) + v


def hands_level(m, t, ctx, p):
    """Every sphere at the same height, following the highest visible hand (no direction): hand at
    p.low (default 0.35 = detection hand_up_at) -> bottom (0), hand at p.high (default 0.9) -> top (1),
    linear in between. Hand height from ctx hands[side]["height"] (0 = hip, 1 = full up).
    p: low, high."""
    hs = [h["height"] for h in (ctx.get("hands") or {}).values() if h is not None]
    if not hs:
        return 0.0
    lo, hi = p.get("low", 0.35), p.get("high", 0.9)
    return min(max((max(hs) - lo) / max(hi - lo, 1e-6), 0.0), 1.0)


def rings(m, t, ctx, p):
    """A fixed height per ring. p: levels {"<layer>": 0..1}, default (other rings)."""
    return p.get("levels", {}).get(str(m["layer"]), p.get("default", 0.0))


def _full_wave_period(ctx, p):
    g = (ctx.get("gesture") or {}).get("duration_s") or p.get("default_gesture_s", 1.5)
    return min(max(g * p.get("speed_scale", 1.5), p.get("min_period_s", 0.8)), p.get("max_period_s", 6.0))


def full_wave(m, t, ctx, p):
    """One full wave: every sphere goes bottom -> top -> bottom once, starting at the centre and
    travelling outward (outer ring delayed by spread * period). The period follows the speed of the
    both-hands gesture: period = gesture duration * speed_scale, clamped to min/max_period_s.
    p: speed_scale, min_period_s, max_period_s, spread, base."""
    T = p.get("_period") or _full_wave_period(ctx, p)
    u = (t - m["r_norm"] * p.get("spread", 0.6) * T) / T
    if 0.0 <= u <= 1.0:
        return 0.5 - 0.5 * math.cos(2 * math.pi * u)
    return p.get("base", 0.0)


def full_wave_duration(ctx, p):
    """How long the one-shot must last to finish the wave (rule "duration_s": "auto")."""
    return _full_wave_period(ctx, p) * (1.0 + p.get("spread", 0.6)) + 0.2


from hunt import Hunt, hunt                      # noqa: E402  (stateful effects: the bridge runs them,
from hand_play import HandPlay, hand_play        # noqa: E402   see hunt.py / hand_play.py)

EFFECTS = {f.__name__: f for f in (level, breathe, wave, ripple, follow, follow_hands, hands_level, full_wave, rings,
                                   hunt, hand_play)}
# stateful effects: the bridge creates one when the rule starts and calls update() every tick,
# the result is ctx[<effect name>] for the motor effect and the bulb effect of the same name
GAMES = {"hunt": Hunt, "hand_play": HandPlay}
# effects that can size a one-shot rule themselves (rule "duration_s": "auto") and fix their period at start
AUTO = {"full_wave": (full_wave_duration, _full_wave_period)}
