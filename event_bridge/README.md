# event_bridge

Axelera detections -> events -> motor motion. Reads the `/meta` stream of `../pose_json_stream.py`
(persons, hands, smile, objects, depth), detects events, and moves the 48 motors.
Drives the motor simulator (`../motor-simulator`) or, on the target, the real motors (`--sink motors`).

Standard library only.

```bash
cd ../motor-simulator && python3 server.py            # simulator + 3D viewer: http://127.0.0.1:8000/
cd ../event_bridge   && python3 bridge.py             # device 192.168.7.137:8080 -> simulator
```

### Mapping the motors to their places: `mapper.py`

The motors are not wired in ring order. `mapper.py` is a web page to say which CAN id sits where;
it writes `layout_target.json` (old file kept as `layout_target.json.bak-<date>`). Stop the bridge first.

```bash
python3 mapper.py --host 0.0.0.0          # on the target -> http://192.168.7.137:8091/
python3 mapper.py --no-can                # on the PC: edit the file only, type the ids by hand
```

The available motors are the ids in `../motor/motor_limits.json`. Every place is prefilled with an id:
the one in the file, else the default numbering (simulator `motors.json`: L0 = can0 2-9, L1 = can0 10-25,
L2 = can1 2-25), skipping ids already used. Bright places = id with limits (driven), grey = no limits
(the bridge skips them). **Drag** an id from "Available motors" onto its place (the ids swap if the place
had one); drag a place onto another place to swap them, or back onto "Available motors" to empty it. Or click a
place, type an id, Enter. This only edits the file, the motors' CAN ids are never changed. **Wiggle** (W) moves the selected place's motor 10 mm up and back
(`--jog-mm`; refused without limits or outside them; always ends with stop) to check it. **Scan bus**
(optional, read-only) marks which ids answer. **Save**, then restart the bridge. "Rotate view" turns the
drawing to match how you stand at the installation. The bus can be changed per place (a bus that cannot be
opened is skipped by the bridge).

**Lights** (DMX RGB, see `../light_bulbs`): every place with a motor can get the DMX start address of
its light, saved as `"dmx": N` in `layout_target.json` (3 channels r g b; `"dmx_channels"` for another
order, e.g. `"drgb"`). Type an address, **Blink** (L) flashes it white on `/dev/dmx` (`--dmx`; every
other DMX channel black meanwhile), select the place of the light that blinked, **Assign light**.
Enter in the address field assigns, selects the next place and proposes the next address (+3).
The address stays with the place when ids are swapped; addresses that share a channel are refused;
a light on a place without motor is not saved. `--no-dmx` (or no adapter): edit only, no Blink.
The bridge does not drive the lights yet.

### On the target (real motors)

Deployed in `root@192.168.7.137:/home/root/axelera/event_bridge` (host, not the container; next to
`../motor` and `../hand_open.py`). For now only motors **2** and **26** are on `can0`: `layout_target.json`
puts them at L2@90 (motor 2) and L1@90 (motor 26).

```bash
cd /home/root/axelera/event_bridge
python3 bridge.py --sink print --layout layout_target.json      # dry run, nothing moves
python3 bridge.py --sink motors --ui-host 0.0.0.0               # real motors, debug page http://192.168.7.137:8090/
python3 bridge.py --sink both --ui-host 0.0.0.0                 # simulator (all 48) + real motors
```

`--sink both` needs the simulator running (`cd ../motor-simulator && python3 server.py --bind 0.0.0.0`,
3D view http://192.168.7.137:8000/). The bridge computes all 48 spheres; each real motor follows the
sphere with the same id in `layout_target.json` (motor 2 = L2@90 outer ring, motor 26 = L1@90 middle ring).

`--sink motors` uses the `"motors"` block of `config.json` (layout, `max_speed_mm_s` motor speed cap,
now 500 mm/s = 4500 dps, so the 1000 mm/s full wave gets flattened). Measured 2026-12-03 on motors 2
and 26 (1080 deg position moves): 900..2250 dps (up to 250 mm/s) all reached on time, overshoot
<= 2 deg (motor 2) / <= 4.6 deg (motor 26, 0.5 mm), settled to <= 0.03 deg p-p, no shaking. Above
250 mm/s is not measured.

**Ring lengths** (`"layer_length_mm"` in config.json): inner L0 **265 mm**, middle L1 **205 mm**, outer
L2 **85 mm**. Every layout the bridge loads (simulator or file) gets `max_length_mm` = that length, so
effects (0..1) span exactly the ring's travel and no rule can ask for more. On the real motors a height
of h mm = `lower_deg` + h x 9 deg (`cm_per_turn` 4 = 9 deg/mm), capped at the ring length and at
`upper_deg` from `../motor/motor_limits.json` (a motor above its ring length at start is brought down).

**Protection** (`MotorSink`, every move goes through `../motor/limited_motor.py` `LimitedMotor`):
only places whose CAN id is in `motor_limits.json` and whose bus is in `motors.buses` (config, default
`["can0"]`, the bus the limits were measured on) are ever contacted; every other place gets no CAN frame
at all (one summary line at start lists them). A bus/id on two places is not driven. Each driven motor
is a `LimitedMotor(lower_deg, min(upper_deg, lower + ring length))`: every command is clamped to that
range before it is sent, so an order above the limit goes to the limit only. A motor that has no limits there, does not
answer is skipped (logged). A motor past a limit by more than 5 deg (overshoot at high speed, a push),
at start or later (angle read every `check_s`, also when still), **recovers by itself**: it is sent
back to the nearest end of its range at `recover_dps` (360), read every tick until it is inside, then
tracks again. Only if it is more than `recover_deg` (360 deg = 40 mm) outside (multi-turn counter
jump after a power cycle, wrong limits: position not trusted) or not back in time is it stopped and
dropped (re-home it with `../motor/init_motor.py --auto`). The bridge starts from the motors' real positions. Smooth tracking (the motors accelerate at 60000 dps/s, so plain
"go to the target now" commands at 20 Hz made them stop and start every tick = shaking): each command aims
`lead_s` (0.15 s) ahead at the speed the target actually moves, the target is low-passed (`smooth_s` 0.15 s)
and changes under `deadband_mm` (1 mm) are not sent while it is still. More smoothing = more lag. On Ctrl+C / SIGTERM every
motor gets `stop`. New motor: `cd ../motor && python3 init_motor.py --id N --auto` first.

Deploy from the PC: `tar czf /tmp/eb.tgz --exclude=__pycache__ event_bridge && scp /tmp/eb.tgz root@192.168.7.137:/tmp/ && ssh root@192.168.7.137 'tar xzf /tmp/eb.tgz -C /home/root/axelera'`

| Option | |
|---|---|
| `--record FILE.jsonl` | also save the raw `/meta` frames (to replay a session later) |
| `--replay FILE.jsonl [--loop]` | use a recording instead of the device |
| `--sink print` | dry run: print the positions instead of sending them |
| `--axelera URL`, `--simulator URL`, `--config FILE`, `--layout motors.json` | overrides |
| `--ui-port 8090` (0 = off), `--ui-host 0.0.0.0` | debug page (default http://127.0.0.1:8090/) |

## Debug page

http://127.0.0.1:8090/ while `bridge.py` runs:

- **Camera & tracking**: the device's video (`/video/<camera>.mjpg`, can be switched off) with what the
  bridge uses drawn over it: main person (yellow, the largest box), other or low-score persons (grey),
  skeleton, hand points, face + smile, watched objects (blue) vs others (grey, dashed),
  the wrists (left orange, right pink; bold circle + vertical line when the hand is up) and the
  L / R hand height bars with the "up" threshold line.
- **Motors (top view)**: current height of every motor (brighter / bigger = higher) and the
  person / left hand / right hand directions.
- **Tracked values**: person x / angle / depth, per hand x / angle / height, smile.
- **Conditions**: raw value of the last frame, debounced state, how long it has been on.
  Untick to force a condition off (its rules stop and it ends like a normal event).
- **Rules**: PLAYING (the one moving the motors), waiting (active but lower priority), disabled.
  Untick to disable a scenario; hover a row for its params. "Enable all" restores everything.
- **Event log**: events, effect changes and UI toggles.

Toggles only live while the bridge runs. To start with some off, add to config.json:
`"disabled": {"conditions": ["smile"], "rules": ["phone shown"]}`.

## How it works

```
/meta frames --> detectors.py --> conditions (debounced) --> rules (config.json) --> effects.py --> speed limit --> sinks.py
```

1. **Conditions** (`detectors.py`), debounced (`on_frames` / `off_frames`, `person_off_frames`):
   `person`, `left_hand_up`, `right_hand_up`, `hand_up` (either; hand height >= `hand_up_at`),
   `both_hands_wave` (pulse), `middle_finger`, `smile`, `object:<label>` for each label in `watch_objects`.
   Left / right are the person's own sides (a person facing the camera has the left hand on the image right).
   Each change is logged as `EVENT <condition> start|end`.
2. **Rules** (`config.json`): `when` a condition is active, play an `effect`.
   `mode: "while"` = as long as the condition holds; `mode: "once"` = for `duration_s` after it starts.
   The active rule with the highest `priority` wins (ties: the most recent). Nothing active -> `idle`.
3. **Effects** (`effects.py`) give each motor a height 0..1 of its range:
   `level`, `breathe`, `wave`, `ripple`, `follow` (low bump toward the person),
   `follow_hands` (one bump per lifted hand), `hands_level` (all up/down with the hand), `full_wave`, `rings` (fixed height per ring).
   Parameters go in the rule's `params`.
4. Positions are speed-limited (`max_speed_mm_s`), sent at `rate_hz` (only when something moves).
   If the device sends nothing for `stale_s`, it counts as "nobody there".

Default rules: someone arrives -> ripple (4 s); person present -> low bump toward the person
(`follow`, `amp` 0.3); smile -> everything up; phone shown -> fast wave (5 s);
a hand up -> **hands up/down** (`hands_level`): ALL spheres go up and down together with the
highest hand, no direction: hand at `low` (0.35 = `hand_up_at`) -> every motor at its minimum,
hand at `high` (0.9) -> every motor at its highest point (ring length, capped at its upper limit),
linear in between. (`follow_hands`, one bump per lifted hand pointing at it, is still available.)
Hand height: 0 = wrist at hip level, 1 = wrist `hand_full_up_torso` (1.3) torso lengths above the
shoulders (arm stretched up), so it does not depend on the distance to the camera. A hand counts as
up from `hand_up_at` (0.35, about mid-chest); below that, the person-follow bump takes over.

**Both hands up and down -> full wave** (`both hands wave`, priority 50): raise both hands
(both >= `gesture_up_at` 0.6, about head height) and lower them again (both <= `gesture_down_at` 0.3).
The time from leaving the low position to being back down (0.2..4 s, `gesture_min_s` / `gesture_max_s`)
sets the speed: every sphere goes bottom -> top -> bottom once, starting at the centre and travelling
outward; wave period = gesture time x `speed_scale` (1.5), clamped to 0.8..6 s. Quick gesture = fast
wave, slow gesture = slow wave. The rule lasts exactly one wave (`"duration_s": "auto"`); a new gesture
restarts it. This rule has its own speed limit (`"max_speed_mm_s": 1000`) so fast waves are not
flattened: check that against what the real motors can do before using it on them.
A rule can override the global `max_speed_mm_s` the same way.

**Middle finger -> inner ring up, the others down** (`middle finger`, priority 60, overrides everything
while it is shown): a hand of the main person, facing the camera (palm or back), with the middle finger
extended (>= `middle_finger_ext` 0.7) and index, ring and pinky curled (<= `middle_finger_curl` 0.35);
thumb ignored. Finger extension comes from the 21 hand landmarks (same bend measure as `../hand_open.py`),
so it needs the hand model running in pose_json_stream.py. Effect `rings`: a fixed height per ring
(`levels` {"0": 1.0}, `default` 0.0). The debug page shows each hand's index/middle/ring/pinky values
and draws the detected middle finger in red.

The person's direction: `camera_angle_range` maps the left..right of the image to motor angles
(default left = 180 deg, right = 0 deg); set it to how the camera faces the installation.

## Lights (`lights.py`, config `"lights"`)

The LED strip (24 LEDs around the base, `../led_strip`) and the RGB bulb on every ball have their
own rules, played at the same time as the motor rule. One list per target; the first rule whose
condition is on plays, none = black.

- `strip`: `person: blue round` (effect `spin`): while a person is there, a blue head with a fading
  tail goes round the ring (`period_s`, `tail_deg`, `direction` ccw/cw, `color`). LED angles come from
  `../led_strip/led_strip.json` (`zero_index`, `direction`).
- `bulbs`: `wave colours` (effect `motor_color`, `"during": "both hands wave"`): a rule with `during`
  plays while that MOTOR rule plays, on its clock and with its params, so every bulb shows its ball's
  height as a colour (`colors`: stops from bottom to top, dim blue → blue → magenta): the colour wave
  runs with the motor wave. First in the list, so it wins over `hand aim` meanwhile.
- `bulbs`: `hand aim` (effect `hand_aim`, while a person is there): each visible hand lights the bulb
  of the ball it aims at, raised or not (`only_raised: false`; `true` = only hands whose `*_hand_up`
  is on): direction = the hand's angle, ring = its height (up to `low` → inner ring, `high` → outer
  ring), like the hand arrows on the debug page. All the other bulbs glow `background` (dim blue,
  so they stay alive; leave it out for black). Only a ball with a DMX address in `layout_target.json`
  (mapper.py) has a bulb: if the aimed ball has none, nothing lights.

Outputs: sink `simulator` / `both` → the simulator (LED ring + bulbs, via the same DMX channels);
`motors` / `both` → the real strip (`/dev/led_strip`) and DMX adapter (`/dev/dmx`) when present.
Sent from background threads (the motor loop never waits). On exit everything goes black. The
debug page shows the playing light rules, where each hand aims and which bulbs are lit. Don't use the
mapper's Blink or the control page's LED buttons while the bridge runs (one writer per device; the
control page refuses).

## Adding things

- New light effect: strip `(led angle, t, ctx, params) -> (r, g, b)` in `STRIP_EFFECTS`, bulbs
  `(places, ctx, active, params) -> ({place: rgb}, info)` in `BULB_EFFECTS` (`lights.py`).

- New effect: a function `(m, t, ctx, params) -> 0..1` in `effects.py`, added to `EFFECTS`.
- New event: compute a raw boolean in `Detector.update()` and add its name to `self.conds`.
- Real motors: `MotorSink` in `sinks.py` (layout `bus` + `can_id` -> `../motor/rmd.py`, one 0xA4 per moved motor per tick).
