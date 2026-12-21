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
    le manege   arm circles (recording 20261221-145410-le_manege; detectors hand_circle, ctx
                hands[side]["circle"] = turn rate): a merry-go-round takes over (fades in with the
                rate, full at mg_full_rate deg/s): mg_horses "horses" per ring bob up and down and the
                whole thing turns the way the arm turns (over the top of the circle), at
                mg_motor_gear x the arm's rate; fairground lights (gold / red / cream / white) chase
                round faster, each horse's crest in its own colour. Circle the other way: it slows
                down and turns back; stop: it coasts to a stop in about mg_coast_s
    the plane   arms spread like wings (recording 20261221-150424-leaning_left_right; wrists
                pl_span_from .. pl_span_full torso lengths apart): the disc becomes one wing, the
                two hands' tips 180 deg apart (centred between where the hands point, the left tip
                on the left hand's side), that banks with the arms (ctx
                wing_bank, up to pl_max_bank deg) through a damped spring, so it moves like a wing
                with some weight; sky colours: low wing deep blue, middle white, high wing gold
    human wave  (recording 20261221-152406-humane_wave_l_r; detectors human_wave): after the
                person's wave the balls answer with a wave going round the rings, clockwise or
                counter-clockwise the way the person's wave moved: a raised spoke (all rings
                together) starts at the tip of the hand the wave started at (the plane's axis)
                and turns hw_turn_deg, hw_slow x slower than the person (hw_min_s .. hw_max_s), sea
                colours (deep blue trough, foam-white crest), then a smaller echo
Parameters: the rule's params (config.json), see DEFAULTS.
"""
import math
import random

DEFAULTS = {
    "base": 0.1, "low": 0.1, "high": 0.75, "min_amp": 0.25, "width_deg": 25.0, "spread_deg": 60.0,
    "spark_speed": 1.8, "spark_life_s": 1.6, "spark_deg_s": 160.0, "max_sparks": 24,
    "both_up": 0.5, "together_torso": 0.45, "together_min_h": 0.15, "burst_s": 1.6, "bg_period_s": 30.0, "bg_level": 0.22,
    # le manege (arm circles, detectors hand_circle)
    "mg_full_rate": 300.0, "mg_spin_up_s": 0.4, "mg_coast_s": 2.5, "mg_motor_gear": 0.15, "mg_light_gear": 0.5,
    "mg_horses": 3, "mg_mid": 0.45, "mg_amp": 0.25,
    # the plane (arms spread like wings, banking left / right)
    "pl_span_from": 1.4, "pl_span_full": 1.9, "pl_mid": 0.5, "pl_gain": 0.5, "pl_max_bank": 50.0,
    "pl_period_s": 0.7, "pl_damping": 0.7, "pl_level_s": 0.3,
    # the answer to a human wave (detectors human_wave)
    "hw_slow": 5.0, "hw_min_s": 3.0, "hw_max_s": 5.0, "hw_turn_deg": 360.0, "hw_width_deg": 50.0,
    "hw_spiral_deg": 0.0, "hw_low": 0.15, "hw_amp": 0.7, "hw_echoes": 1, "hw_echo_gap_s": 0.8,
}

SEA = [(0, 20, 110), (0, 120, 255), (0, 230, 220), (200, 255, 255)]   # trough -> crest (foam)

SKY = [(0, 10, 120), (0, 90, 255), (150, 210, 255), (255, 255, 230), (255, 170, 20)]   # low wing -> high wing

# le manege: fairground lights per ring (inner -> outer), horse colours on the crests
MG_RINGS = [[(255, 255, 255), (255, 180, 60)],                       # inner: white / warm white
            [(255, 150, 0), (255, 0, 40), (255, 150, 0), (255, 255, 160)],  # middle: gold red gold cream
            [(255, 190, 0), (255, 0, 0)]]                             # outer: gold / red chase
MG_HORSES = [(255, 0, 120), (0, 120, 255), (0, 230, 80), (180, 0, 255), (255, 90, 0), (0, 220, 220)]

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
        self.ring_n = {m["id"]: sum(1 for q in places if q["radius_mm"] == m["radius_mm"]) for m in places}
        self.rng = random.Random(seed)
        self.state = {"heights": {}, "colors": {}}

    def start(self, now, ctx):
        self.t0, self.last = now, now
        self.sparks = []                 # {angle, ring_u, dir, t, color, k}
        self.bursts = []                 # (t, color)
        self.together = False
        self.spark_t = {}                # side -> last spark time
        self.n_sparks = self.n_bursts = 0
        self.mg_rate = 0.0               # le manege: smoothed arm turn rate (deg/s, signed)
        self.mg_motor = self.mg_light = 0.0   # its rotation (deg) for the horses / the lights
        self.mg_on = False
        self.pl = 0.0                    # the plane: how much it is on (0..1)
        self.pl_bank, self.pl_vel = 0.0, 0.0  # its bank (deg, spring-damped) and bank rate
        self.pl_axis = None              # installation angle of the left wing tip
        self.pl_on = False
        w = ctx.get("human_wave") or {}
        self.hw_seen = w.get("n", 0) - (1 if w.get("recent") else 0)   # a fresh wave started us: answer it
        self.hw = []                     # answer waves: {t0, from (angle), dur, amp}
        self.n_waves = 0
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
            if (h.get("speed", 0.0) >= p["spark_speed"] and now - self.spark_t.get(side, 0.0) >= 0.08
                    and self.pl < 0.5):                      # banking wings throw no sparks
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
               and not self.mg_on and not any(h.get("circle") for h in hands.values())
               and min(h["height"] for h in hands.values()) >= p["together_min_h"])
        if tog and not self.together:
            self.bursts.append((now, _hue(self.rng.random())))
            self.n_bursts += 1
            self.log("HAND PLAY hands together: burst")
        self.together = tog
        self.bursts = [b for b in self.bursts if now - b[0] < p["burst_s"]]

        # le manege: arm circles spin a merry-go-round, it coasts to a stop when they end
        dt = min(max(now - self.last, 0.0), 0.2)
        self.last = now
        rates = [h.get("circle", 0.0) for h in hands.values() if h.get("circle")]
        if rates:
            target, tau = max(rates, key=abs), p["mg_spin_up_s"]
        else:
            target, tau = 0.0, p["mg_coast_s"]
        self.mg_rate += (target - self.mg_rate) * (1.0 - math.exp(-dt / tau))
        self.mg_motor += self.mg_rate * p["mg_motor_gear"] * dt
        self.mg_light += self.mg_rate * p["mg_light_gear"] * dt
        mg = _clamp(abs(self.mg_rate) / p["mg_full_rate"])
        if (mg > 0.3) != self.mg_on:
            self.mg_on = mg > 0.3
            self.log("HAND PLAY manege " + (f"turning {'+' if self.mg_rate > 0 else '-'}" if self.mg_on
                                            else "stopping"))

        self._plane(ctx, hands, dt)
        self._answer_waves(now, ctx, hands)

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
            if self.pl > 0.0:                                            # the plane: one tilted wing
                ph, pc = self._plane_ball(m)
                h = h + (ph - h) * self.pl
                c = _over(c, pc, self.pl)
            if self.hw:                                                  # answering a human wave
                kW = [self._wave_ball(m, wv, now) for wv in self.hw]
                k, W = max(x[0] for x in kW), max(x[1] for x in kW)    # all waves together
                h = h + (p["hw_low"] + p["hw_amp"] * k - h) * W
                c = _over(c, _grad(SEA, 0.15 + 0.85 * k), W)
            if mg > 0.0:                                                 # le manege on top
                mh, mc = self._manege(m, ru, mg)
                h = h + (mh - h) * mg
                c = _over(c, mc, mg)
            heights[pl] = _clamp(h)
            colors[pl] = tuple(int(round(_clamp(v, 0, 255))) for v in c)
        self.state = {"heights": heights, "colors": colors, "sparks": len(self.sparks),
                      "both_up": both_up, "together": tog, "n_sparks": self.n_sparks, "n_bursts": self.n_bursts,
                      "manege": round(self.mg_rate),
                      "plane": round(self.pl_bank) if self.pl > 0.3 else None,
                      "waves": self.n_waves, "wave_now": bool(self.hw)}
        return self.state

    def _tips(self, hands):
        """Installation angles of the left / right wing tips: 180 deg apart, centred between where
        the hands point (as the plane); None without both hands (then the plane's last axis)."""
        if len(hands) == 2:
            la = hands["left"].get("aim", hands["left"]["angle"])
            ra = hands["right"].get("aim", hands["right"]["angle"])
            mid = (ra + ((la - ra + 180.0) % 360.0 - 180.0) / 2.0) % 360.0
            a1, a2 = (mid + 90.0) % 360.0, (mid - 90.0) % 360.0
            left = a1 if _adist(a1, la) <= _adist(a2, la) else a2
            return left, (left + 180.0) % 360.0
        if self.pl_axis is not None:
            return self.pl_axis, (self.pl_axis + 180.0) % 360.0
        return None

    def _answer_waves(self, now, ctx, hands):
        """A new human wave (ctx human_wave n went up): the balls answer with a wave going round
        the rings (all rings together, a raised spoke), starting at the tip of the hand the
        person's wave started at and turning the way the wave moved (ctx turn: clockwise or
        counter-clockwise), hw_turn_deg in hw_slow x the person's time (hw_min_s .. hw_max_s: the
        motors need the time), plus hw_echoes smaller echoes hw_echo_gap_s apart."""
        p = self.p
        w = ctx.get("human_wave") or {}
        if w.get("n", 0) > self.hw_seen:
            self.hw_seen = w["n"]
            tips = self._tips(hands)
            if tips is not None:
                start = tips[0] if w.get("from") == "left" else tips[1]
                dur = min(max(w.get("dur", 0.6) * p["hw_slow"], p["hw_min_s"]), p["hw_max_s"])
                turn = 1 if w.get("turn", 1) >= 0 else -1
                for i in range(int(p["hw_echoes"]) + 1):
                    self.hw.append({"t0": now + i * p["hw_echo_gap_s"], "from": start, "dur": dur,
                                    "amp": 1.0 / (1 + i), "turn": turn})
                self.n_waves += 1
                self.log(f"HAND PLAY human wave from the {w.get('from')} hand ({w.get('dur')} s): "
                         f"answering from {start:.0f} deg, turning {'+' if turn > 0 else '-'}"
                         f"{p['hw_turn_deg']:.0f} deg in {dur:.1f} s")
        self.hw = [wv for wv in self.hw if now - wv["t0"] < wv["dur"]]

    def _wave_ball(self, m, wv, now):
        """One ball of an answer wave: (crest 0..1, weight 0..1). The crest is a spoke at
        from + turn x hw_turn_deg x progress (hw_spiral_deg: the inner rings lag behind, 0 = all
        rings together); the weight fades in / out at the ends."""
        p = self.p
        age = now - wv["t0"]
        if age < 0:
            return 0.0, 0.0
        u = age / wv["dur"]                                   # 0 .. 1
        lag = p["hw_spiral_deg"] * (1.0 - self.ring_u[m["id"]])
        crest = wv["from"] + wv["turn"] * (p["hw_turn_deg"] * u - lag)
        k = math.exp(-((_adist(m["angle_deg"], crest) / p["hw_width_deg"]) ** 2)) * wv["amp"]
        W = _clamp(min(u / 0.08, (1.0 - u) / 0.12))
        return k, W

    def _plane(self, ctx, hands, dt):
        """The plane: arms spread (wrists >= pl_span_from .. pl_span_full torso lengths apart) ->
        the disc becomes one wing, banking with the arms. The bank follows the wrist-to-wrist tilt
        (ctx wing_bank) through a damped spring (pl_period_s, pl_damping): it has a little weight
        and swings through like a wing instead of jumping with every detection."""
        p = self.p
        apart, bank = ctx.get("hands_apart"), ctx.get("wing_bank")
        target_pl = 0.0
        if apart is not None and bank is not None and len(hands) == 2:
            target_pl = _clamp((apart - p["pl_span_from"]) / max(p["pl_span_full"] - p["pl_span_from"], 1e-6))
            L, R = hands["left"], hands["right"]
            # wing axis: the two hands 180 deg apart, centred between where they point (the
            # middle of the two aims), the left tip on the left hand's side
            la, ra = L.get("aim", L["angle"]), R.get("aim", R["angle"])
            pa = (ra + ((la - ra + 180.0) % 360.0 - 180.0) / 2.0) % 360.0
            a1, a2 = (pa + 90.0) % 360.0, (pa - 90.0) % 360.0
            axis = a1 if _adist(a1, la) <= _adist(a2, la) else a2
            if self.pl_axis is None or self.pl < 0.05:
                self.pl_axis = axis
            else:                                                       # turn the axis smoothly
                d = (axis - self.pl_axis + 180.0) % 360.0 - 180.0
                self.pl_axis = (self.pl_axis + d * (1.0 - math.exp(-dt / 0.5))) % 360.0
        else:
            bank = 0.0
        if dt > 0:
            self.pl += (target_pl - self.pl) * (1.0 - math.exp(-dt / p["pl_level_s"]))
            target = max(-p["pl_max_bank"], min(p["pl_max_bank"], bank or 0.0)) if target_pl > 0 else 0.0
            w = 2.0 * math.pi / p["pl_period_s"]
            acc = w * w * (target - self.pl_bank) - 2.0 * p["pl_damping"] * w * self.pl_vel
            self.pl_vel += acc * dt
            self.pl_bank += self.pl_vel * dt
        if (self.pl > 0.5) != self.pl_on:
            self.pl_on = self.pl > 0.5
            self.log("HAND PLAY plane " + ("on" if self.pl_on else "off"))

    def _plane_ball(self, m):
        """One ball of the wing: height along the wing axis (s = -1 right tip .. +1 left tip),
        sky colours by height (deep blue low wing -> white -> gold sunlit high wing)."""
        p = self.p
        if self.pl_axis is None:
            return p["pl_mid"], SKY[2]
        s = math.cos(math.radians(m["angle_deg"] - self.pl_axis)) * self.r_norm[m["id"]]
        tilt = math.sin(math.radians(self.pl_bank)) / math.sin(math.radians(p["pl_max_bank"]))
        lift = p["pl_gain"] * tilt * s                                  # -gain .. +gain
        h = p["pl_mid"] + lift
        return h, _grad(SKY, 0.5 + lift / (2 * p["pl_gain"]))

    def _manege(self, m, ru, mg):
        """One ball of the merry-go-round: (height, colour). Horses (mg_horses crests per ring,
        neighbouring rings offset by half a horse) bob up and down while the whole thing turns with
        the arm (mg_motor_gear of its rate); fairground lights chase round faster (mg_light_gear),
        the inner ring the other way; each crest (a horse) wears its own colour."""
        p = self.p
        ri = int(round(ru * (len(MG_RINGS) - 1)))
        n = max(1, int(p["mg_horses"]))
        rel = (m["angle_deg"] - self.mg_motor) % 360.0
        phi = n * math.radians(rel) + ri * math.pi
        h = p["mg_mid"] + p["mg_amp"] * mg * math.sin(phi)
        pal = MG_RINGS[ri]
        n_ring = self.ring_n[m["id"]]
        light = self.mg_light * (-0.7 if ri == 0 else 1.0)
        k = int(((m["angle_deg"] - light) % 360.0) / (360.0 / n_ring))
        c = pal[k % len(pal)]
        bright = 0.35 + 0.65 * mg
        c = tuple(v * bright for v in c)
        crest = max(0.0, math.sin(phi)) ** 3
        horse = MG_HORSES[(int(rel / (360.0 / n)) + 2 * ri) % len(MG_HORSES)]
        return h, _over(c, horse, crest)


def hand_play(m, t, ctx, p):
    """Motor effect: the height the hand play wants for this ball (bridge.py runs it)."""
    st = ctx.get("hand_play") or {}
    return st.get("heights", {}).get(m["id"], p.get("base", DEFAULTS["base"]))


def hand_play_bulbs(places, ctx, active, p):
    """Bulb effect: the hand play colours (a bulb rule with "during": the hand play rule)."""
    st = ctx.get("hand_play") or {}
    return dict(st.get("colors", {})), {}
