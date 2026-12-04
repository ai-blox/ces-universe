# Motor simulator

Virtual model of the motor installation: 48 motors on 3 concentric rings
(8 + 16 + 24, equally spaced) under a plate, each moving a sphere up and down above it. A Python server holds
the current state, programs push positions to it over HTTP, and a 3D browser viewer shows
every sphere live.

Python 3 standard library only, nothing to install. three.js 0.160.0 is vendored in
`web/vendor/`, so the viewer works offline.

```bash
python3 server.py                 # viewer: http://127.0.0.1:8000/
python3 send_state.py --wave 10   # demo motion from another terminal
```

`--bind 0.0.0.0` accepts connections from other machines, `--port`, `--config`, `--quiet`.

## Files

| File | What |
|---|---|
| `motors.json` | all motors and their configuration (generated, can be edited by hand) |
| `generate_config.py` | regenerates `motors.json` (ring counts, radii, buses, limits at the top) |
| `server.py` | HTTP server: state, REST API, live events, serves the viewer |
| `web/index.html` | 3D viewer (three.js) |
| `send_state.py` | command-line client + `Simulator` class to use from other Python code |

## Addressing a motor

`L<layer>@<angle>`, e.g. `L0@45` = inner ring, motor at 45°. Layer 0 is the inner ring.
0° is the +X axis, angles go counter-clockwise seen from above.
Spacing: L0 every 45°, L1 every 22.5°, L2 every 15°.
`<bus>:<can_id>` (e.g. `can1:3`) also works.

## motors.json

```json
{"id": "L1@22.5", "bus": "can0", "can_id": 11, "layer": 1, "angle_deg": 22.5,
 "radius_mm": 300, "min_length_mm": 0, "max_length_mm": 205, "current_position_mm": 0}
```

- Position = height of the sphere above the plate in mm: `min_length_mm` = down, `max_length_mm` = up.
- `current_position_mm` is the start position. Running states are not written back to the file.
- Defaults: rings at 150 / 300 / 450 mm radius (about the same spacing, ~118 mm, on every ring),
  travel per ring 265 / 205 / 85 mm (inner / middle / outer), sphere 30 mm.
- CAN buses: the two inner rings on `can0` (L0 = IDs 2–9, L1 = IDs 10–25), the outer ring on `can1`
  (L2 = IDs 2–25). IDs start at 2 on each bus and increase with the angle (RMD motors accept 1–32).

## API

| | |
|---|---|
| `GET /api/config` | contents of motors.json, plus `led_strip` (`count`, `zero_index`, `direction`, `radius_mm`, `angles_deg` per LED number) |
| `GET /api/state` | `{"seq", "t", "positions": {id: mm}, "leds": [[r, g, b] per LED number]}` |
| `GET /api/events` | Server-Sent Events, the state above pushed on each change |
| `POST /api/state` | set positions, values are clamped to each motor's [min, max] |
| `POST /api/reset` | back to `current_position_mm` |

`POST /api/state` bodies (can be combined):

```json
{"positions": {"L0@45": 120, "can1:3": 50}}
{"positions": [{"layer": 0, "angle": 45, "position_mm": 120}, {"bus": "can1", "can_id": 3, "position_mm": 50}]}
{"all": 150}
{"layers": {"1": 200}}
{"led_ranges": [[0, 10, 255, 0, 0]]}       LED strip: start (incl.), stop (excl.), r g b = the strip's own command
{"leds": [[255, 0, 0], [0, 255, 0], ...]}  every LED by number
{"led_angles": {"90": [0, 0, 255]}}        the LED nearest to an angle (motor angles: 0 = +X, ccw)
```

Bulbs: every ball has an RGB light. Which DMX address drives which ball comes from
`../event_bridge/layout_target.json` (`"dmx"` start address + `"dmx_channels"`, default `rgb`, written
by mapper.py; re-read when it changes, `--layout` for another file):

```json
{"bulbs": {"L1@90": [255, 0, 0]}}          by place
{"bulbs_all": [0, 0, 255]}                 every ball
{"dmx": {"4": [255, 0, 0]}}                the light at DMX start address 4
{"dmx_universe": [255, 0, 0, 0, 255, 0]}   channel values from channel 1, like the real adapter: every
                                           mapped light takes its colour from its own channels (r g b w d x)
```

The state carries `bulbs` ({place: [r, g, b]}) and `dmx_map` ({place: {dmx, channels}}).

LED strip: the ring of LEDs around the base, from `../led_strip/led_strip.json` (`count`, `zero_index`
= the LED at 0°, `direction` ccw / cw; `--leds ''` = none). The control page's LED commands are sent
here too, so the viewer shows what the real strip shows.

Reply: `{"ok", "seq", "applied", "clamped": [ids], "errors": [...]}`.

```bash
curl -X POST localhost:8000/api/state -H 'Content-Type: application/json' -d '{"positions":{"L0@45":120}}'
```

## Viewer

Drag to rotate, right-drag to pan, scroll to zoom; 3D / top / side presets. Hover a sphere for its values;
click a sphere or a table row to select it and move it with the slider (this sends to the server).
"smooth" animates between updates (display only, the state itself jumps). Layers can be hidden.
The buttons (all up / middle / down, wave demo, reset) send to the server like any other client.
A ball with its bulb on takes the bulb's colour and glows (off = its layer colour); the tooltip, the
selected-motor box and the table's "bulb" column show its DMX address. Bulbs panel: all / mapped
only / off (simulator only, nothing goes to the real DMX lights).
The LED ring sits on the edge of the base plate; LED 0 is labelled (all numbers with "labels").
LED strip panel: all / off / chase demo (goes round in LED-number order, to check `zero_index` and
`direction`); simulator only, nothing reaches the real strip.
