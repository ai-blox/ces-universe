# control: one page to run the installation

```bash
cd /home/root/axelera/control
python3 control.py                 # http://192.168.7.137:8070/
# in the background (survives the ssh session):
setsid nohup python3 control.py > /tmp/control_server.log 2>&1 < /dev/null &
```

| section | what it does |
|---|---|
| Services | start / stop / log / link of **AI** (systemd `axelera-autostart`, :8080), **Simulator** (`../motor-simulator/server.py`, :8000), **Bridge** (`../event_bridge/bridge.py --sink motors\|both\|simulator`, :8090), **Mapper** (`../event_bridge/mapper.py`, :8091). Copies started by hand are recognised (script + working dir from /proc) and stopped by PID (SIGTERM; the bridge then stops its motors). Logs of what this page started: `/tmp/control/<name>.log`. |
| Health check | `../motor/health.py -n N` (read-only), output in the console, summary line; **All to bottom** (`health.py --action lowest`) |
| Init motors | `../motor/init_motor.py --auto --id <selected>`: all off → move them all down by hand → **Enter** → each climbs to its top in turn (upper limit = top − margin, then roll back). **q** / **Ctrl+C** buttons for the script's questions |
| Acceleration | in the Init section: read / write the position acceleration + deceleration of the selected motors (`init_motor.py --show-accel` / `--accel A --decel D`, flash); optionally written during the init. Init sets the lower limit at *bottom margin* (default 45°) above the hand-set bottom. Init defaults (form, screen calibration, `init_motor.py`): speed 350 dps, hit at 1.2 A, top margin 45°, bottom margin 45° |
| Console | output of the running job; **Enter**, **q**, **Ctrl+C** go to its stdin / as SIGINT |
| LED strip | `../led_strip` (USB 303a:a1b2 at `/dev/led_strip`): LEDs *from*..*to* (exclusive) to a colour, all on / off (needs `count` in `led_strip.json`). Animations later |

## Screen and autostart

The Waveshare ESP32-S3-LCD-3.16 on USB (firmware: `../esp32-s3-lcd`, its "control" page) shows the
IP and UP/DOWN of **eth0** and of the **laptop port** at all times (`--ifaces A B`, a name or
`mac:xx:..`), plus what runs. The laptop port is the onboard port with MAC `00:07:32:cf:5e:b6`
(eth1 today), static **10.42.0.100/24**, no gateway, pinned by MAC (`../tools/network`, see below).
A laptop on it: static 10.42.0.x/24 (e.g. 10.42.0.10), then http://10.42.0.100:8070/. The **BOOT** button answers:
short press = yes / go, hold 1.5 s = no / cancel. `--no-screen` leaves the screen alone.

Autostart is **on by default** (`python3 control.py`; `--no-autostart` = status only, nothing
started). At boot: `axelera-control.service`, see the file to install it. On the screen, can0 is
the **outer ring** and can1 the **two inner rings**.

1. **CAN check** of every `--bus` (`control.py --can-check -n 100`, output in the console): motors
   answer, no duplicate ID, no lost reply in `-n` single-try reads per motor, no foreign frames,
   every motor of the limits file answers. Failed: the screen says why; press = check again,
   hold = go on anyway (it checks again by itself every 30 s).
2. **Calibrate all motors?** press or no answer in `--ask-timeout` s (20) = yes, hold = no (nothing moves before the
   "move them down" prompt below is answered with a press).
   A bar counts the seconds down. Yes: `init_motor.py --auto` on each bus in turn with every
   motor found; the screen says when to move the motors down by hand (press = go, hold = cancel =
   Ctrl+C), then shows a progress bar while every motor is zeroed, then one while the motors go
   up one after the other (which motor, its angle and current).
3. **Start** the bridge (`--sink`, default motors). The AI is not started here: systemd starts it
   at boot (`axelera-autostart`), the screen only shows its state. Then the screen shows
   the status and the animation playing; if the bridge stops, a press starts it again.
4. **Stop the bridge from the screen**: hold BOOT on the "System running" page -> "Stop the event
   bridge?" (a bar counts 8 s down): press = stop it, wait = nothing happens. Only the bridge stops
   (SIGTERM: motors stopped where they are, lights off); the AI keeps running, and no CAN check /
   calibration runs again. The "Bridge stopped" page then offers press = start it again. Also
   with `--no-autostart`.
5. **Camera page**: press BOOT on the "System running" page -> the camera picture (416x312, ~3
   per second, `camview.py`) with the person the bridge follows in a thick yellow box + skeleton
   ("P<id>", ids stable from the AI stream), the others in grey; on the right "Person <id>", how many
   people are in view, score / distance, what the bridge plays. Press = back, hold = "Stop the event
   bridge?"; back by itself after 5 min. Needs the screen firmware with the camera page
   (`cam` command) and cv2 + numpy on the box (there). Pictures come from the AI's `/bin/<camera>`
   and the main person from the bridge's `/api/state` (no bridge: the largest box).

Needs `../esp32-s3-lcd/host/service/lcd_link.py` on the target (the screen link) and the udev rule
`../esp32-s3-lcd/host/93-control-screen.rules` in `/etc/udev/rules.d/`: the screen (303a:1001) is
`/dev/control_screen` whatever ttyACM number it gets. Without the rule, the first
`/dev/serial/by-id/usb-Espressif*` port is used (could be the LED strip, also an Espressif device).

CAN: health / init / all-to-bottom (one job at a time) and the bridge exclude each other: anything
that would use the bus while the bridge or a job runs is refused (the header shows why). The mapper
is not checked: don't Wiggle while something else drives the motors. No login: the page is for the local network only.

## Static laptop port (tools/network)

| file | installed as | what |
|---|---|---|
| `10-lan-static.network` | `/etc/systemd/network/` | systemd-networkd: MAC `00:07:32:cf:5e:b6` -> 10.42.0.100/24, no DHCP, no gateway, set even without a cable |
| `90-lan-static-unmanaged.conf` | `/etc/NetworkManager/conf.d/` | NetworkManager leaves that MAC alone (both managers run on the target) |

Apply without a reboot: `nmcli general reload conf; networkctl reload; networkctl reconfigure eth1`.
Another board (other MAC): change the MAC in both files and `LAN_STATIC_MAC` in `control.py`.
