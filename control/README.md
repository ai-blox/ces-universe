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
| Acceleration | in the Init section: read / write the position acceleration + deceleration of the selected motors (`init_motor.py --show-accel` / `--accel A --decel D`, flash); optionally written during the init. Init sets the lower limit at *bottom margin* (default 20°) above the hand-set bottom |
| Console | output of the running job; **Enter**, **q**, **Ctrl+C** go to its stdin / as SIGINT |
| LED strip | `../led_strip` (USB 303a:a1b2 at `/dev/led_strip`): LEDs *from*..*to* (exclusive) to a colour, all on / off (needs `count` in `led_strip.json`). Animations later |

CAN: health / init / all-to-bottom (one job at a time) and the bridge exclude each other: anything
that would use the bus while the bridge or a job runs is refused (the header shows why). The mapper
is not checked: don't Wiggle while something else drives the motors. No login: the page is for the local network only.
