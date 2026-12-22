# Configuration backup of the box (192.168.7.137), 2026-12-22

A copy of every configuration file of the installation as it was on the box, byte for byte
(md5 checked against the box). Paths mirror the box:

- `axelera/` = `/home/root/axelera/`
- `etc/` = `/etc/`

| File | What |
|---|---|
| `axelera/event_bridge/config.json` | bridge rules, effects, lights, thresholds (4 m distance, idle, follow cone...) |
| `axelera/event_bridge/direction.json` | direction: zero 268.1°, mirror off, left/right correction factors |
| `axelera/event_bridge/layout_target.json` | which motor (bus + CAN id) and which DMX bulb sit at each place (mapper) |
| `axelera/motor/motor_limits.json` | per-motor limits, can0 (outer ring) |
| `axelera/motor/motor_limits_can1.json` | per-motor limits, can1 (two inner rings) |
| `axelera/led_strip/led_strip.json` | LED strip layout |
| `axelera/light_bulbs/lights.json` | DMX lights |
| `axelera/motor-simulator/motors.json` | simulator ring layout |
| `etc/axelera/axelera-autostart.sh` | AI start script (camera `rotate180:`) |
| `etc/systemd/system/axelera-autostart.service`, `axelera-control.service` | systemd units (AI, control + screen) |
| `etc/udev/rules.d/90-can.rules`, `etc/udev/can-names.sh` | fixed CAN names can0 / can1 |
| `etc/udev/rules.d/91-dmx.rules`, `92-led-strip.rules`, `93-control-screen.rules` | /dev/dmx, /dev/led_strip, /dev/control_screen |
| `etc/systemd/network/10-lan-static.network`, `etc/NetworkManager/conf.d/90-lan-static-unmanaged.conf` | laptop port 10.42.0.100/24 pinned by MAC |

Differences with the working copies in the repo at backup time: `event_bridge/layout_target.json`,
`motor/motor_limits.json` and `control/axelera-control.service` differ (the box has the real ones);
`direction.json` and `motor_limits_can1.json` exist only on the box. Everything else is identical.

## Restore

These files are calibration and mapping data of the real installation. Restore only on purpose,
one file at a time, after comparing with what is on the box (md5), and back up the box file first:

```bash
F=event_bridge/direction.json
ssh root@192.168.7.137 "cp /home/root/axelera/$F /home/root/axelera/$F.bak-\$(date +%Y%m%d-%H%M%S)"
scp config_backup/box-20261222/axelera/$F root@192.168.7.137:/home/root/axelera/$F
```

Then restart the part that reads it (bridge, control service or AI).
