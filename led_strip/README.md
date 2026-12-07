# led_strip

AIBLOX LED strip: USB `303a:a1b2` (manufacturer AIBLOX, product "LED STRIP", serial `PRDTBL-LED`),
custom firmware, USB CDC serial port (`/dev/ttyACM*`). Another actuator next to the motors and
the DMX lights.

**Protocol**: one text line per command, `<start> <stop> <r> <g> <b>\n`: LEDs `start` (inclusive)
to `stop` (exclusive), colour 0..255 each. Example: `0 10 255 0 0` = LEDs 0..9 red.
`S\n` (show) puts the colours set so far on the LEDs: a frame is its lines then `S`, so the LEDs
refresh once per frame (no flicker). `C\n` (clear) turns every LED black at once. Every line is
answered `OK`. All the host code (CLI, `anim`, the bridge, the control page) sends `S` after its
lines (`LedStrip.show()`); `raw` sends only what you type (`raw S` to show). An older firmware
without `S` refreshes on every line and answers `S` with "Invalid format" + `OK`: it still works,
but `anim` flickers.

**`/dev/led_strip`**: fixed alias from the udev rule `92-led-strip.rules` (matches 303a:a1b2,
whatever ttyACM number it gets; also keeps ModemManager away from it on a desktop PC). Installed
on the target in `/etc/udev/rules.d/` (`/etc` is a persistent overlay), then
`udevadm control --reload && udevadm trigger --action=change --subsystem-match=tty`.
On a PC: `sudo cp 92-led-strip.rules /etc/udev/rules.d/` + the same reload; your user needs the
`dialout` group.

```
python3 led_strip.py set 0 10 255 0 0        # LEDs 0..9 red
python3 led_strip.py set 0 10 red            # same
python3 led_strip.py fill blue               # whole strip (needs "count" in led_strip.json)
python3 led_strip.py off
python3 led_strip.py chase                   # one LED runs along: count the LEDs / see the order
python3 led_strip.py raw "0 5 0 0 255"       # one line as is, prints any reply
python3 led_strip.py angle 90 red            # the LED nearest to 90°
python3 led_strip.py map                     # LED number -> angle
python3 led_strip.py anim spin               # play an animation alone (no camera / bridge), Ctrl-C stops
python3 led_strip.py anim --list             # effects + the strip rules of ../event_bridge/config.json
python3 led_strip.py anim spin --color red --period 2 --tail 120 --direction cw --base 0.05
python3 led_strip.py anim --rule "person: blue round"    # effect + params of a bridge rule
python3 led_strip.py anim spin --sim         # also on the simulator's ring (--sim-only: no strip needed)
python3 led_strip.py --debug anim spin       # print every line sent (->) and the strip's replies (<-)
```

**Animations without the full system**: `anim` runs the event bridge's strip effects
(`../event_bridge/lights.py`, `STRIP_EFFECTS`: `spin` = the round, `solid`, ...) straight on the
strip, the same way the bridge does (20 frames/s, only the changed LEDs sent). New effects added
there are available here at once. Don't run it while the bridge drives the strip.

**Ring**: 24 LEDs around the base, under the balls. `led_strip.json`: `zero_index` = the LED number
at 0° (same angles as the motors: 0° = +X = L0@0, counter-clockwise seen from above), `direction` =
the way the LED numbers go seen from above (`ccw` or `cw`). To find them: `chase` and look where
LED 0 lights and which way it runs. `led_angle(cfg, i)` / `led_at_angle(cfg, deg)` /
`led_angles(cfg)` convert (for the animations). The simulator draws the ring from the same file.

| file | |
|---|---|
| `led_strip.py` | `LedStrip` class (port kept open, standard library only) + CLI |
| `led_strip.json` | `port` (default `/dev/led_strip`), `count` (24), `zero_index`, `direction`, `radius_mm` (simulator drawing) |
| `92-led-strip.rules` | udev rule for the `/dev/led_strip` alias (copy of the one on the target) |

The control page (`../control`, :8070) has an LED strip section: a range to a colour, all on / off;
each command goes to the strip and to the simulator's LED ring (`../motor-simulator`).
Animations: `../event_bridge/lights.py` (bridge config `lights`), or `anim` above to test them alone.
