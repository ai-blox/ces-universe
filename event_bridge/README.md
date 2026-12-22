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
| `--record FILE.jsonl` | also save the raw `/meta` frames (to replay a session later; with video: the page's Recording panel) |
| `--replay FILE.jsonl [--loop]` | use a recording instead of the device (also a recording's `frames.jsonl`) |
| `--sink print` | dry run: print the positions instead of sending them |
| `--axelera URL`, `--simulator URL`, `--config FILE`, `--layout motors.json` | overrides |
| `--ui-port 8090` (0 = off), `--ui-host 0.0.0.0` | debug page (default http://127.0.0.1:8090/) |

## Debug page

http://127.0.0.1:8090/ while `bridge.py` runs:

- **Camera & tracking**: the device's video (`/video/<camera>.mjpg`, can be switched off) with what the
  bridge uses drawn over it: main person (yellow, sticky: see below), other or low-score persons (grey),
  skeleton, hand points, face + smile, watched objects (blue) vs others (grey, dashed),
  the wrists (left orange, right pink; bold circle + vertical line when the hand is up) and the
  L / R hand height bars with the "up" threshold line.
- **Motors (top view)**: current height of every motor (brighter / bigger = higher) and the
  person / left hand / right hand directions.
- **Tracked values**: person x / angle / depth, per hand x / angle / height, smile.
- **Conditions**: raw value of the last frame, debounced state, how long it has been on.
  Untick to force a condition off (its rules stop and it ends like a normal event).
- **Rules**: PLAYING (the one moving the motors), waiting (active but lower priority), disabled.
  Untick to disable a scenario; hover a row for its params. "Enable all" switches everything on.
- **Event log**: events, effect changes and UI toggles.
- **Recording**: see below.

Toggles only live while the bridge runs. Opt-in rules: config.json
`"disabled": {"rules": ["someone arrives", "smile", "middle finger", "phone shown"]}` starts them
switched off; tick one on the page to use it until the bridge restarts ("Enable all" switches them
on too), or take it out of the list to have it on by default.

## Recording (video + data, to make new animations): `recorder.py`

Recording panel of the debug page: a name (optional), **● Record** / **■ Stop**, then the list of
recordings with their files (click to download / play) and a delete button. A recording stops by
itself after `recording.max_s` (1800 s) and does not start with less than `recording.min_free_gb`
(2 GB) free. Same from a script: `POST /api/record {"action": "start", "name": "..."}` /
`{"action": "stop"}`, `GET /api/recordings`, `GET /rec/<dir>/<file>`.

One directory per recording in `recording.dir` (`../recordings` = `/home/root/axelera/recordings`),
named `<YYYYmmdd-HHMMSS>[-name]`:

| File | |
|---|---|
| `video.mp4` | the camera, H.264 (Rockchip hardware encoder), made after the stop from `video.mjpg` (the raw JPEGs, kept if the encode fails; a recording left as `.mjpg` by a bridge stop is encoded at the next bridge start) |
| `frames.jsonl` | one line per video frame, in video order: `{"i", "t", "meta"}`; `meta` = the AI's output for that exact frame (persons + 17 keypoints, hands + 21 points, face / smile, objects, depth) |
| `motion.jsonl` | one line per bridge tick (`rate_hz`): `t`, `rule` + `effect` playing, `rule_t` (s since it started), `conds` (active conditions), `ctx` (person angle, hands angle / height, fingers, gesture...), `pos` (every motor in mm, in `session.json` `motors` order) |
| `session.json` | start / stop, frame count + fps, the motor layout (id, layer, angle, radius, min / max mm), the rules + detection settings used, the event log of the recording |

Sync: video frame *i* = line *i* of `frames.jsonl`; `frames.jsonl` and `motion.jsonl` share the `t`
clock. A new rule / effect can be tried against the same people:
`python3 bridge.py --replay ../recordings/<dir>/frames.jsonl --sink print` (or `--sink simulator`).
The video comes from the AI's `/stream/<camera>`, opened only while recording: the size the AI
streams at (`pose_json_stream.py --video-scale`, default 0.5 = 320x240 for the 640x480 camera; ~0.6 MB/s
raw). The coordinates in `meta` are always in camera pixels (`meta.size`, 640x480): scale them by
video width / `meta.size[0]` to draw on the video.

## How it works

```
/meta frames --> detectors.py --> conditions (debounced) --> rules (config.json) --> effects.py --> speed limit --> sinks.py
```

1. **Conditions** (`detectors.py`), debounced (`on_frames` / `off_frames`, `person_off_frames`):
   `person`, `left_hand_up`, `right_hand_up`, `hand_up` (either; hand height >= `hand_up_at`),
   `both_hands_wave` (pulse), `middle_finger`, `finger_gun`, `smile`, `object:<label>` for each label in `watch_objects`.
   Left / right are the person's own sides (a person facing the camera has the left hand on the image right).
   Each change is logged as `EVENT <condition> start|end`.
   A person farther than `max_person_distance_m` (4 m; their depth, a person without one is kept)
   is ignored, as if not there: people walking by in the back don't trigger anything.
   Everything follows the **main person**, who sticks: first the largest box, then each frame the
   box overlapping the previous one (IoU >= `main_min_iou` or centre within `main_max_jump` box
   widths), whatever the stream's ids. Lost (pose dropout) = last values held `main_hold_s` (no jump
   to someone in the background); then the largest box again. Someone else takes over only by
   staying `main_switch_ratio` x bigger for `main_switch_s` (stepping in front of the player).
2. **Rules** (`config.json`): `when` a condition is active, play an `effect`.
   `mode: "while"` = as long as the condition holds; `mode: "once"` = for `duration_s` after it starts.
   The active rule with the highest `priority` wins (ties: the most recent). Nothing active -> `idle`.
3. **Effects** (`effects.py`) give each motor a height 0..1 of its range:
   `level`, `breathe`, `wave`, `ripple`, `follow` (low bump toward the person),
   `follow_hands` (one bump per lifted hand), `hands_level` (all up/down with the hand), `full_wave`, `rings` (fixed height per ring),
   `hunt` (a game, see below: the bridge runs its state, `effects.GAMES`), `hand_play` (same, below).
   Parameters go in the rule's `params`.
4. Positions are speed-limited (`max_speed_mm_s`), sent at `rate_hz` (only when something moves).
   If the device sends nothing for `stale_s`, it counts as "nobody there".

Default rules: person present -> low bump toward the person (`follow`, `amp` 0.3); finger guns ->
the **hunt** game (below);
opt in (off at start, see Debug page): someone arrives -> ripple (4 s), smile -> everything up,
phone shown -> fast wave (5 s), middle finger (below), hands up/down (below, replaced by hand play);
a hand up or moving -> **hand play** (`hand_play.py`, made from the recording
`20261221-140914-random_hand_movements`; condition `hand_play` = a hand up, or a hand above
`hand_play_min_height` 0.15 moving faster than `hand_play_speed` 2 torso lengths/s; stays on
`hand_play_off_frames` 25 frames). Motors + bulbs (bulb rule `hand play`, `"during": "hand play"`):
- each hand raises a bump of balls where it points (left / right of the body, like the gun aim):
  higher hand = higher bump, on the ring that matches the height (low -> inner, high -> outer); arm
  spread out sideways = wider bump. Left hand warm colours (magenta -> orange -> yellow as it rises),
  right hand cool (blue -> cyan -> green);
- fast hands throw **sparks**: lit, raised balls that run around the ring in the direction the hand
  moved and fade out (`spark_speed` 1.8, `spark_life_s` 1.6), colour shifting with the speed;
- **both hands up** (>= `both_up` 0.5): everything up, rotating rainbow;
- **hands together** (wrists closer than `together_torso` 0.45 torso lengths, both above
  `together_min_h`): a ring of a new colour ripples out from the centre;
- the other bulbs drift slowly through dim blue / purple / teal;
- **le manège** (from the recording `20261221-145410-le_manege`): make big circles with an arm
  (windmill, either arm, either way) -> a merry-go-round takes over: 3 "horses" per ring bob up and
  down while the whole thing turns the way your hand goes over the top of the circle, faster when
  you circle faster; fairground lights (gold / red / cream / white) chase round, each horse's crest
  in its own colour. Circle the other way: it turns back; stop: it coasts to a stop (~2.5 s).
  Detection (condition `hand_circle`, also turns hand play on): the wrist's angle around its
  shoulder sweeps >= `circle_min_deg` 300° within `circle_window_s` 1.5 s, arm out
  (>= `circle_min_r` 0.4 torso lengths); about 0.8 s after the circles start. A circling arm is
  not a finger gun for `gun_after_circle_s` (2 s). Settings: `mg_*` in the rule's params
  (`mg_motor_gear` 0.15: the horses turn at 0.15 x the arm's rate; `mg_light_gear` 0.5 for the lights).
- **the plane** (from the recording `20261221-150424-leaning_left_right`): spread both arms like
  wings (wrists >= `pl_span_full` 1.9 torso lengths apart, fading in from `pl_span_from` 1.4) and
  lean left / right -> the disc becomes one tilted wing: the two hands' tips 180° apart (centred
  between where the hands point, the left tip on the left hand's side), the wing banks with the
  wrist-to-wrist line (ctx `wing_bank`, up to `pl_max_bank` 50°) through a damped spring
  (`pl_period_s` 0.7, `pl_damping` 0.7), so it swings like a wing with a little weight instead of
  jumping with every frame. Sky colours: low wing deep blue, middle white, high wing gold
  (sunlit). `pl_gain` 0.5 = how far the tips go up / down around `pl_mid` 0.5.
- **the human wave** (from the recording `20261221-152406-humane_wave_l_r`): do the dance wave (arms
  out, a ripple from one hand through the elbows to the other hand) -> the balls answer with a wave
  going round the rings, clockwise or counter-clockwise the way your wave moved (same mapping as
  the hand angles / le manège): a raised spoke (all rings together) starts at the tip of the hand
  your wave started at (the plane's axis) and turns `hw_turn_deg` 360°, `hw_slow` 5x slower than
  you (`hw_min_s` 3 .. `hw_max_s` 5 s: with a `hw_width_deg` 50° crest that keeps the inner ring
  (265 mm travel) near the 400 mm/s limit), sea colours (deep blue trough, foam-white crest), then
  a smaller echo 0.8 s later. `hw_spiral_deg` > 0 makes the inner rings lag (a spiral).
  Detection (condition `human_wave`, also turns hand play on; ctx `human_wave` = count, from / to
  side, duration, turn +1 / -1):
  peaks of each wrist / elbow height above the shoulder line; a wave = the first wrist peaks
  (>= `hw_min_h` 0.15) and drops again quickly (>= `hw_sharp_drop` 0.2 in 0.4 s: a plane's wing
  stays up), the other wrist peaks 0.3 .. 1.2 s later, its elbow peaked in between, and at each
  wrist peak the other wrist is >= `hw_anti` 0.6 torso lengths lower (see-saw). Found 4 of 4 in
  the recording, none in the plane / manège / duck hunt recordings, 2 in the random hand
  movements one (spread-arm flapping, close to a wave). About 0.2 s after the wave reaches the
  second hand.
All settings: the rule's `params` (`hand_play.DEFAULTS`). The debug page shows each hand's reach /
speed, the hand distance and the hand play state.

The old **hands up/down** (`hands_level`, opt in): ALL spheres go up and down together with the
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

**Middle finger -> inner ring up, the others down** (`middle finger`, opt in, priority 60, overrides
everything while it is shown): a hand of the main person, facing the camera (palm or back), with the middle finger
extended (>= `middle_finger_ext` 0.7) and index, ring and pinky curled (<= `middle_finger_curl` 0.35);
thumb ignored. Finger extension comes from the 21 hand landmarks (same bend measure as `../hand_open.py`),
so it needs the hand model running in pose_json_stream.py. Effect `rings`: a fixed height per ring
(`levels` {"0": 1.0}, `default` 0.0). The debug page shows each hand's index/middle/ring/pinky values
and draws the detected middle finger in red.

The person's direction: `camera_angle_range` maps the left..right of the image to motor angles
(default left = 180 deg, right = 0 deg); set it to how the camera faces the installation.

## Game: hunt (`hunt.py`, finger guns)

Made from the recording `20261221-134715-duck_hunt_1` (someone "shooting" with finger guns).
Rule `hunt` (priority 55, plays while `finger_gun` is on) + the bulb rule `hunt` (`"during": "hunt"`):

- **Start**: hold up a finger gun (index out, the other fingers curled, hand above the hips) ->
  every ball rises (`height` 0.8), every bulb a colour of the rainbow (by angle, slowly turning).
- **Aim**: the ball each gun points at is lit white: direction = the hand left / right of the body
  (`gun_aim_gain`), ring = the hand's height (`aim_low` 0.12 -> inner ring, `aim_high` 0.35 -> outer ring).
- **Shoot**: the recoil flick (the wrist jumps up, `shot_vy` 1.5 torso lengths/s; the hand must come
  back down before the next shot): every shot brings one ball down (red): the aimed one, or if that
  one is already down the still-up ball closest to the aim (`ring_cost_deg` 30 per ring away). It comes back up with its
  colour after `back_s` (8 s); when every ball is down, they all come back.
- **End**: no finger gun for `gun_off_frames` (60 frames, ~2 s): the game stops (`GAME over: N hits`
  in the log), the other rules take over.

Detection settings in `"detection"` (`gun_*`, `shot_*`, see detectors.py), game settings in the rule's
`params` (`hunt.DEFAULTS`: height, aim range, back_s, colours). The debug page shows each hand's gun
state / shots / aim (dashed arrows in the top view) and how many balls are shot. Try it on the
recording: `python3 bridge.py --replay ../recordings/20261221-134715-duck_hunt_1/frames.jsonl --sink simulator`.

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
