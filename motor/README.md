# RMD-L-4015 motor over CAN (RK3588 target)

MyActuator RMD-L-4015 (model `L4015-2`), driven over CAN from the target
`root@192.168.7.137` through a CANable2 USB adapter (slcan firmware). The same scripts also
work over RS485 (`--port /dev/ttyUSB0`). Protocol: `Motor Motion Protocol V4.2-250208.pdf`.

| | |
|---|---|
| Target | `ssh root@192.168.7.137` (password in `../info.txt`), code in `/home/root/axelera/motor` |
| Runs on | the target **host** (not inside the Voyager container), Python 3.10, standard library only |
| Adapter | CANable2 `16d0:117e` -> `/dev/ttyACM0` -> `can0` (slcan) |
| Bus | **1 Mbit/s** (`slcand -s8`); the motor does not answer at any other rate |
| Motors | CAN IDs **2** and **3** (send 0x140+ID, reply 0x240+ID), 24 V |
| Scale | 4 cm per motor turn (1 cm = 90 deg) |

## 1. Bring the CAN bus online

**Now (two gs_usb / candleLight adapters `1d50:606f`):** nothing to do. udev names them by serial
number and sets 1 Mbit/s at every plug-in / boot (`can/90-can.rules` + `can/can-names.sh`,
installed as `/etc/udev/rules.d/90-can.rules` and `/etc/udev/can-names.sh`):

| serial | interface |
|---|---|
| `0038003A4730510220353346` | `can0` |
| `003300435550530F20303731` | `can1` |

**One limits file per bus** (the motor IDs repeat: can0 and can1 both have IDs 2..25):
`can0` → `motor_limits.json` (as before), `can1` → `motor_limits_can1.json`, any `canN` →
`motor_limits_canN.json` (`init_motor.limits_file`). Every tool picks the file from `--port`
(`init_motor.py --port can1 ...` writes `motor_limits_can1.json`); `health.py --port can0 can1`
checks both buses, each against its own file. The control page, the mapper and the bridge do the same.

Any other CAN adapter gets the next free `canN` (never can0 / can1), also 1 Mbit/s. A swapped-in
adapter: add its serial (`cat /sys/class/net/canX/device/../serial`) to `MAP` in `can-names.sh`.
Check without changing anything: `DRYRUN=1 /etc/udev/can-names.sh`; what it did at boot:
`journalctl -t can-names` (or `logread | grep can-names`).

**Old setup (CANable2 with slcan firmware),** on the target, as root:

```bash
pkill slcand; sleep 1                          # stop an old instance (if any)
slcand -o -c -s8 /dev/ttyACM0 can0             # -s8 = 1 Mbit/s  (-o open, -c close on exit)
sleep 1
ip link set can0 up
```

slcan speed codes: `-s4` 125k, `-s5` 250k, `-s6` 500k, **`-s8` 1M**. The target booted with
`-s6` (500k) once. At that rate the motor stays silent and nothing reports an error.

Not persistent: after a target reboot, run the commands again.

### Check that the motor answers

```bash
candump -t d can0 &                       # watch the bus
python3 -c 'from rmd import RMDMotor; print(RMDMotor("can0").scan_ids())'   # IDs on the bus
cansend can0 142#9A00000000000000         # status of motor 2
#   -> can0 242 [8] 9A 1B 00 00 EE 00 00 00   = 27 C, 0x00EE = 23.8 V, error 0
kill %1
```

Seeing only your own frames (`142 ...`) and no `242` reply means the motor is not answering
(see troubleshooting).

## 2. Troubleshooting: "suddenly can't talk to the motor"

Symptom: `TimeoutError: no reply to cmd 0x.. on CAN`. The frames show up in `candump`, but
there is no reply, `can0` is still `UP` and `tx_errors` is 0.

Cause (seen 2026-11-18): the motor lost power or was power-cycled while frames were being
sent. With no node to ACK them, the CANable went **bus-off**. Its slcan firmware does not
recover on its own and does not report bus-off to Linux.

Fix: restart the adapter (motor powered):

```bash
pkill slcand; sleep 1; slcand -o -c -s8 /dev/ttyACM0 can0; sleep 1; ip link set can0 up
```

Still nothing:
- `ps | grep slcand` should show exactly one `slcand ... -s8 ...` process.
- `ls /dev/ttyACM0` (adapter present?) and `dmesg | tail` (USB disconnects?).
- Is the motor powered? Check CANH/CANL wiring and the 120 ohm termination.
- Unknown ID: `RMDMotor("can0").scan_ids()` asks IDs 1..32 one by one.
- Occasional `no reply` with several motors (2026-11-20, motors 2/3/4: 2-4% of replies lost
  even at idle, more while moving; the reply never shows up in `candump`): an electrical problem.
  Check with all power off: CANH-CANL should measure ~60 ohm (one 120 ohm terminator at each END
  of the bus). ~40 or ~30 ohm = too many terminators. Also: common GND between the CANable and the
  motor supply, twisted pair, short stubs. `rmd.py` retries commands that are safe to repeat
  (`RMDMotor.RETRIES`, count in `RMDMotor.lost_replies`). Relative moves (0xA8), set-zero and reboot
  are never repeated.
- `init_motor.py` enables the CAN ID filter on the motor it sets up (skip with `--no-can-filter`).
  A lost reply during the `--auto` climb is tolerated. The motor is stopped only if it stays
  silent for `--comm-timeout` s (default 0.5).
- Bus flooded with `300 [8] 79 00 01 ...` frames (`candump can0`), every command times out:
  a 0x300 broadcast was sent with two or more motors on the bus. Each motor replies on 0x300,
  the other motors take that reply as a new request, and they ping-pong forever (~1700
  frames/s, seen 2026-11-20). Only a power cycle stops it. **Never send anything to 0x300
  with more than one motor connected.** The CAN ID filter (0x20 index 0x02 = 1, in flash,
  active after a restart, enabled on motors 2/3/4) makes the motors ignore 0x300.

## 3. Deploy from the PC

```bash
cd ces/axelera
tar czf /tmp/motor.tgz motor/*.py motor/motor_limits.json hand_open.py
sshpass -p '<pwd>' scp /tmp/motor.tgz root@192.168.7.137:/tmp/
sshpass -p '<pwd>' ssh root@192.168.7.137 'mkdir -p /home/root/axelera && tar xzf /tmp/motor.tgz -C /home/root/axelera'
```

The limits are written on the target (`init_motor.py`). Copy `motor_limits.json` back to the
PC after changing them, and don't overwrite the target's copy with an old one.

## 4. Scripts

All of them take `--port can0` (default) or `--port /dev/ttyUSB0 --baud 115200` (RS485),
plus `--id N`. Run them with `ssh -t` (interactive).

| Script | What |
|---|---|
| `rmd.py` | driver: RS485 + SocketCAN transport, reads, position/speed/torque control, zero, PID (0x30-0x32), acceleration (0x42/0x43) |
| `init_motor.py` | interactive setup (curses): jog, set the limits, change the ID. `--auto`: automatic zero + find the top |
| `limited_motor.py` | prompt to move in cm inside the limits (`1.5`, `+0.5`, `s 2`, `min`, `max`, `reset`, `q`) |
| `tune_motor.py` | show / set / test / optimize the PID gains, save them to flash |
| `hand_motor.py` | drive the motor from hand openness (`../hand_open.py`, /meta stream) |
| `motor_limits.json` | limits written by `init_motor.py`, one entry per motor ID (`{"motors": {"2": {...}, "3": {...}}}`); ID 2: 0 .. 2712.35, ID 3: 0 .. 1427.68 deg |
| `backup/` | earlier versions (target backup from 2026-11-18 13:37, old PC/RS485 limits of motor ID 1) |

```bash
cd /home/root/axelera/motor

# limits: automatic (free shaft -> move to the bottom by hand -> Enter -> zero -> drives up until it hits)
python3 init_motor.py --id 2 --auto --max-current 0.5 --speed 30
# several motors: all off -> move them ALL to the bottom by hand -> Enter -> each climbs in turn
python3 init_motor.py --id 2 26 3 --auto --max-current 0.5 --speed 30
# limits: manual (arrow keys to jog, u / d to set the limits, i to change the ID)
python3 init_motor.py --id 2

# move in cm inside the limits
python3 limited_motor.py --id 2 [--speed 4] [--accel CM_S2] [--poll-verify]
# moves return at once by default (target sent, no polling). --poll-verify waits for each
# move, stops the motor if it leaves the limits and prints the timing.

# gains
python3 tune_motor.py --id 2                 # show
python3 tune_motor.py --id 2 --test          # smoothness test (small moves near the bottom)
python3 tune_motor.py --id 2 --optimize      # sweep spd_kp, asks before saving to flash
python3 tune_motor.py --id 2 --set spd_kp=0.15 --save

# hand control
python3 hand_motor.py --hand 0 [--dry-run]
```

`init_motor.py --auto` options: `--max-current` (A, "hit an object"), `--speed` (dps),
`--max-travel` (deg), `--backoff` (deg below the hit = upper limit), `--grace` (s at start
where current/stall are ignored). It writes the zero (0x64 + reset) and the limits to flash and
to `motor_limits.json`, under this motor's ID only. The other motors' entries are kept.

Several motors on one bus:
- Without `--id`, `init_motor.py` scans IDs 1..32. If more than one motor answers, pass `--id N`.
  `limited_motor.py`, `tune_motor.py` and `hand_motor.py` also need `--id` once the file holds
  more than one motor.
- Changing the ID (`i`) uses 0x20/0x05, sent only to this motor. Power-cycle the motor afterwards.
  It refuses an ID that another motor already uses. Never use the 0x79 broadcast
  (`cansend can0 300#7900000000000003`, `RMDMotor.set_id_broadcast`) with several motors
  connected: every motor on the bus takes the new ID.
- Add a new motor (factory ID 1) alone on the bus, or use `--id 1` if no other motor has ID 1.

## 5. Tuning (saved in the motor's flash 2026-11-18)

| gain | value | note |
|---|---|---|
| spd_kp | **0.15** | factory 0.05 gives stick-slip below ~45 dps; 0.3 and up oscillates |
| spd_ki | 0.001 | factory. 10x oscillates |
| pos_kp | 0.3 | factory. 2x oscillates |
| pos_ki / pos_kd | 0.01 / 0.5 | factory. pos_kd has no measurable effect |
| cur_kp / cur_ki | 0.2 / 0.05 | factory |

With spd_kp 0.15, a move holds its speed within +/-1-4 dps at 10-45 dps with no stalls.
Overshoot is 0.05-0.4 deg up to 45 dps and 1-1.8 deg at 360 dps.
Position acceleration was set to 60000 dps/s (667 cm/s^2, `limited_motor.py --accel`). That makes
very hard starts and stops; lower it if the mechanics jerk.

## 6. Safety rules

- Before any move, check that the multi-turn angle is inside `motor_limits.json`. The
  multi-turn counter has jumped after power cycles before (once ~20 turns): re-run
  `init_motor.py --auto` if `limited_motor.py` says the motor is outside the limits.
- End every test with `stop()` (the scripts do this on exit and on Ctrl+C).
- `reset` in `limited_motor.py` moves without the limit guard: check the distance it prints.
