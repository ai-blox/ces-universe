# light_bulbs: DMX RGB lights

DMX512 output from the target (root@192.168.7.137, `/home/root/axelera/light_bulbs`) through the
FTDI FT232R USB-DMX adapter (generic FTDI strings = Open DMX style: the PC makes the DMX signal
itself, break + 250 kbaud 8N2). Standard library only (the target has no pyserial).

**`/dev/dmx`**: fixed alias of the adapter, whatever ttyUSB number it gets, from the udev rule
`91-dmx.rules` (matches its serial number A50285BI, so other FTDI adapters don't get it). Installed
on the target in `/etc/udev/rules.d/` (`/etc` is a persistent overlay on `/data`, the root fs is
read-only). New adapter: put its `ID_SERIAL_SHORT` (`udevadm info -q property -n /dev/ttyUSB0`) in
the rule, copy it there again, then `udevadm control --reload && udevadm trigger --action=change
/sys/class/tty/ttyUSB0`.

| file | |
|---|---|
| `dmx.py` | `DMXPort` (512-channel buffer, `set(address, values)`, `send()`, `hold(s)`), `RDM` (discovery, device info) |
| `lights.py` | command line: `list`, `set`, `off`, `find` |
| `lights.json` | port (`/dev/dmx`) and the lights: name, DMX start address, channel layout |
| `91-dmx.rules` | udev rule for the `/dev/dmx` alias (copy of the one on the target) |
| `.dmx_state.json` | last value of every channel (so setting one light keeps the others), not in git |

```bash
cd /home/root/axelera/light_bulbs
python3 lights.py list                       # lights.json + RDM discovery
python3 lights.py find --to 30               # each address lights up white in turn: which light is where
python3 lights.py set red                    # all lights in lights.json
python3 lights.py set "#ff8000" bulb1        # by name
python3 lights.py set 0,0,255 @1 @4          # by start address (--channels rgb by default)
python3 lights.py set white --dimmer 60      # dimmed
python3 lights.py set blue --forever         # keep sending (lights that go dark without signal)
python3 lights.py off
```

`lights.json`: `{"port": "/dev/dmx", "lights": [{"name": "bulb1", "address": 1, "channels": "rgb"}]}`.
`channels`: one letter per DMX channel from the start address: `r g b`, `w` (white = min(r,g,b)),
`d` (master dimmer), `x` (unused, 0). Example: `"drgbxxx"` for a 7-channel light with the dimmer first.
Check the light's manual / its DMX mode menu for the address and the channel order.

**Listing the lights.** DMX is one-way; only RDM (E1.20) lets lights answer. `list` runs RDM
discovery, but on 2026-12-03 nothing answered, not even the echo of our own packet: this adapter
is transmit only (like most Open DMX dongles). So the lights cannot be listed automatically with it.
Use `find` and write the addresses into `lights.json`. To list them over RDM you need an
RDM-capable interface (e.g. Enttec DMX USB Pro with RDM, or an RS485 adapter with direction
control) AND lights that support RDM.

Measured: 32 DMX frames/s (512 channels) with the break made by `TIOCSBRK`/`TIOCCBRK`.
