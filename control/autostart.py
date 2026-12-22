"""autostart: bring the installation up from the control screen (control.py, on by default;
--no-autostart only shows the status).

  1. CAN check, every bus (control.py --can-check, run as a job: its output is on the web page
     console too): the interface is up, motors answer, no ID is answered by 2+ motors, -n reads
     per motor lose no reply, no foreign frames, every motor of the bus's limits file answers.
     Failed: the screen says why; BOOT press = check again, hold = go on anyway. It also checks
     again by itself every `retry_s` s.
  2. "Calibrate all motors?" BOOT press = yes, hold = no; no answer within `ask_timeout` s = YES
     (a bar counts the seconds down; nothing moves before the "bottom" prompt is answered).
     Yes: init_motor.py --port <bus> --auto --id <every motor found> on each bus in turn (can0 = "outer ring", can1 = "two inner rings" on the screen).
     The motors go OFF; the screen asks to move them all to the bottom by hand, BOOT press =
     Enter (go), hold = cancel the calibration (Ctrl+C: motors stopped). Then a progress bar
     for zeroing every motor, then one for the climbs, naming the motor going up and its angle.
     A motor that fails: press = go on with the next one, hold = stop there.
  3. Start the event bridge. The AI is not started here: systemd starts it at boot
     (axelera-autostart.service); the screen only shows its state.
  4. Then the screen shows what runs and the animation the bridge plays now ("Playing: <rule>
     (<effect>)", from its /api/state, every second); if the bridge stops, BOOT press starts it again.
     BOOT hold while it runs: "Stop the event bridge?" (press = yes within 8 s, else nothing):
     stops only the bridge (its motors stop), not the AI; no CAN check / calibration again; then
     press = start it again. Works with --no-autostart too.
     BOOT press while it runs: the camera page (camview.py): the picture with the person the
     bridge follows boxed, ~3 pictures/s; press = back, hold = "Stop the event bridge?";
     back by itself after camera_s (5 min).

The web page keeps working meanwhile; a job started from it makes the autostart wait.
"""
import json
import os
import re
import threading
import time
import urllib.request

from camview import CamView

ASK_HINT = "press or wait = YES    hold = NO"
# what the screen calls each bus
BUS_NAMES = {"can0": "outer ring", "can1": "two inner rings"}


def ring(bus):
    return BUS_NAMES.get(bus, bus)


def Ring(bus):
    r = ring(bus)
    return r[:1].upper() + r[1:]


# init_motor.py --auto output (see auto_setup / zero_motor / climb there)
RE_ZERO_START = re.compile(r"\bmotor (\d+): writing current position to ROM", re.M)
RE_ZERO_DONE = re.compile(r"\bmotor (\d+): multi-turn angle after reset", re.M)
RE_CLIMB = re.compile(r"^=== motor (\d+) \((\d+)/(\d+)\) ===", re.M)
RE_RESULT = re.compile(r"^motor (\d+): (ok|FAILED|skipped)(.*)$", re.M)
RE_LIVE = re.compile(r"\r\s*(-?[\d.]+) deg\s+(-?\d+) dps\s+(-?[\d.]+) A")
# calibration from the screen (init_motor.py --auto); same values as init_motor.py's defaults
# and the web page's Init form: speed dps, hit at A, top margin deg, bottom margin deg
INIT_ARGS = ["--speed", "350", "--max-current", "1.2", "--backoff", "45", "--bottom-margin", "45"]


class Autostart(threading.Thread):
    def __init__(self, screen, svc, job, start_job, start_bridge, buses, reads=100,
                 ask_timeout=20.0, retry_s=30.0, sink="motors", auto=True, bridge_port=8090,
                 ai_port=8080, camera_s=300.0):
        super().__init__(daemon=True, name="autostart")
        self.screen, self.svc, self.job = screen, svc, job
        self.cam = CamView(screen, ai_port=ai_port, bridge_port=bridge_port) if screen else None
        self.camera_s = camera_s
        self.start_job, self.start_bridge = start_job, start_bridge
        self.buses, self.reads, self.sink = buses, reads, sink
        self.ask_timeout, self.retry_s, self.auto = ask_timeout, retry_s, auto
        self.bridge_port = bridge_port
        self.stopped_here = False        # the bridge was stopped from the screen: offer to start it
        self.step = "idle"
        self.detail = ""

    def state(self):
        return {"enabled": self.auto, "step": self.step, "detail": self.detail}

    def say(self, step, title, text="", hint="", bar=None, bar_text=""):
        changed = (step, text) != (self.step, self.detail)
        self.step, self.detail = step, text
        if self.screen:
            self.screen.show(title, text, hint, bar, bar_text)
        if changed and step != "calibrate":       # calibrate: progress lines, they are in the job log
            print(f"autostart: [{step}] {title}: {text}".replace("\n", " | "), flush=True)

    def wait_press(self, timeout):
        if self.screen is None:
            time.sleep(timeout or 1.0)
            return None
        return self.screen.wait_press(timeout)

    def clear_presses(self):
        if self.screen:
            self.screen.clear_presses()

    # --- jobs ---------------------------------------------------------------------------
    def run_job(self, name, argv, title):
        """Start a job when CAN is free (waits for a job started from the web page)."""
        while True:
            try:
                return self.start_job(name, argv)
            except RuntimeError as e:
                self.say("waiting", title, f"waiting: {e}")
                time.sleep(2)

    def output(self, since=0):
        st = self.job.state(since)
        return st["out"], st["len"]

    def wait_job(self, on_text=None):
        """Wait for the job to end; on_text(new_text, all_text) is called on new output."""
        seen = 0
        while True:
            out, n = self.output(seen)
            if n != seen and on_text:
                on_text(out)
            seen = n
            if not self.job.running():
                return self.job.state(0)["exit"]
            time.sleep(0.3)

    # --- 1. CAN check --------------------------------------------------------------------
    def can_check(self):
        self.say("can check", "Checking CAN", " + ".join(ring(b) for b in self.buses) +
                 f"\nduplicate IDs, losses ({self.reads} reads per motor)")
        argv = [os.path.join(os.path.dirname(os.path.abspath(__file__)), "control.py"),
                "--can-check", "--bus", *self.buses, "-n", str(self.reads)]
        self.run_job("can check", argv, "CAN check")
        self.wait_job()
        res = None
        for line in self.job.state(0)["out"].splitlines():
            if line.startswith("CANCHECK "):
                try:
                    res = json.loads(line[9:])
                except ValueError:
                    pass
        return res

    @staticmethod
    def summary(res):
        if res is None:
            return "the check crashed: see the console on the web page"
        parts = []
        for bus, r in res["buses"].items():
            parts.append(f"{Ring(bus)}: " + (f"{len(r['found'])} motors OK" if r["ok"]
                                             else "; ".join(r["problems"])))
        return "\n".join(parts)

    # --- 2. calibration ------------------------------------------------------------------
    def calibrate(self, found):
        for bus, ids in found.items():
            if not ids:
                continue
            if not self.calibrate_bus(bus, ids):
                return False
        return True

    def calibrate_bus(self, bus, ids):
        """init_motor.py --auto on one bus. Screen: the 'move them down' prompt, then a progress
        bar for the zeroing of every motor, then one for the climbs, naming the motor that moves."""
        n = len(ids)
        title = Ring(bus)
        argv = ["init_motor.py", "--port", bus, "--auto", *INIT_ARGS, "--id", *map(str, ids)]
        self.run_job("init", argv, f"Calibrate: {ring(bus)}")
        self.clear_presses()
        answered = 0                        # output length when we last answered a prompt
        cancelled = False
        while self.job.running():
            out, total = self.output(0)
            fresh = out[answered:]
            prompt = None
            if "then press Enter" in fresh:
                prompt = ("bottom", f"{title}: to the bottom",
                          f"{n} motors are OFF.\nMove them ALL down by hand.", "press = GO    hold = cancel")
            elif "Continue with the next motor?" in fresh:
                res = RE_RESULT.findall(out)
                mid, why = (res[-1][0], res[-1][2].lstrip(": ")) if res else ("?", "")
                prompt = ("failed", f"Motor {mid} failed", why or "see the web console",
                          "press = next motor    hold = stop")
            if prompt:
                self.say("calibrate", prompt[1], prompt[2], prompt[3])
                p = None
                while p is None and self.job.running():
                    p = self.wait_press(0.5)
                if p is None:
                    break
                answered = total
                if prompt[0] == "bottom":
                    if p == "short":
                        self.job.send("\n")
                    else:
                        self.job.interrupt()
                        cancelled = True
                else:
                    self.job.send("\n" if p == "short" else "q\n")
                continue
            self.progress(bus, ids, out)
            time.sleep(0.3)
        code = self.wait_job()
        out = self.job.state(0)["out"]
        bad = [(m, r) for m, r, _ in RE_RESULT.findall(out) if r != "ok"]
        if cancelled:
            self.say("calibrate", f"{title}: cancelled", "motors stopped")
        elif code == 0:
            self.say("calibrate", f"{title}: done", f"{n} motors calibrated", bar=1.0, bar_text=f"{n}/{n}")
        else:
            self.say("calibrate", f"{title}: done", f"{n - len(bad)} OK, {len(bad)} failed: " +
                     " ".join(m for m, _ in bad) if bad else f"exit code {code}: see the web console",
                     bar=1.0, bar_text=f"{n - len(bad)}/{n}")
        time.sleep(4)
        return not cancelled

    def progress(self, bus, ids, out):
        """Calibration progress from the init_motor.py output so far."""
        n = len(ids)
        climbs = RE_CLIMB.findall(out)
        if climbs:                                   # phase 2: one motor after the other goes up
            mid, i, _ = climbs[-1]
            results = RE_RESULT.findall(out)
            done = len(results)
            failed = sum(1 for _, r, _ in results if r != "ok")
            here = out[out.rindex(f"=== motor {mid} "):]
            if re.search(rf"^motor {mid}: (ok|FAILED)", here, re.M):
                what = "done"
            elif f"motor {mid}: rolling back" in here or f"motor {mid}: hit at" in here:
                what = "hit the top, backing off"
            else:
                live = RE_LIVE.findall(here)
                what = (f"going up  {float(live[-1][0]):.0f} deg  {float(live[-1][2]):.2f} A"
                        if live else "going up")
            text = f"motor {mid}: {what}" + (f"\n{failed} failed so far" if failed else "")
            self.say("calibrate", f"Moving up: {ring(bus)}", text,
                     bar=done / n, bar_text=f"{min(int(i), n)}/{n}")
        elif RE_ZERO_START.search(out):              # phase 1: every motor zeroed at the bottom
            started = RE_ZERO_START.findall(out)
            done = len(RE_ZERO_DONE.findall(out))
            self.say("calibrate", f"Zeroing: {ring(bus)}", f"motor {started[-1]}",
                     bar=done / n, bar_text=f"{done}/{n}")
        else:
            self.say("calibrate", f"{Ring(bus)}", "starting...")

    # --- 3. start ------------------------------------------------------------------------
    def start_system(self):
        """The event bridge only: the AI has its own systemd unit (axelera-autostart)."""
        while True:
            if self.svc.status()["bridge"]["running"]:
                return
            self.say("start", "Starting", f"event bridge (sink {self.sink})...")
            try:
                self.start_bridge(self.sink)
                return
            except (RuntimeError, ValueError) as e:
                self.say("start", "Bridge did not start", str(e), "press = retry")
                self.clear_presses()
                self.wait_press(self.retry_s)

    # --- 4. running ----------------------------------------------------------------------
    def playing(self):
        """The animation the bridge plays now: 'rule (effect)', 'idle (effect)', or None if it does
        not answer (starting up)."""
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{self.bridge_port}/api/state", timeout=1) as r:
                s = json.load(r)
        except (OSError, ValueError):
            return None
        rule, effect = s.get("current"), s.get("current_effect") or "?"
        if not rule:
            return f"idle ({effect})"
        return rule if rule.replace(" ", "_") == effect else f"{rule} ({effect})"

    def ask_stop_bridge(self):
        """BOOT held on the running page: confirm, then stop only the bridge (SIGTERM: it stops
        its motors). The AI, the CAN check and the calibration are not touched; the "Bridge
        stopped" page then offers to start it again (press)."""
        self.clear_presses()
        wait = 8.0
        end = time.time() + wait
        while True:
            left = end - time.time()
            if left <= 0:
                self.say("running", "Not stopped", "the bridge keeps running")
                time.sleep(1)
                return
            self.say("confirm stop", "Stop the event bridge?",
                     "motors stop where they are, lights off\nthe AI keeps running",
                     "press = YES, stop    wait = no", bar=left / wait, bar_text=f"{left:.0f} s")
            p = self.wait_press(min(0.25, left))
            if p == "short":
                break
            if p == "long":                               # still holding / held again: ignore
                continue
        self.say("stopping", "Stopping the bridge", "motors stop...")
        try:
            msg = self.svc.stop("bridge")
        except Exception as e:                            # noqa: BLE001  (show it, keep the screen alive)
            msg = f"stop failed: {e}"
        self.stopped_here = True
        print(f"autostart: bridge stopped from the screen: {msg}", flush=True)
        self.say("stopped", "Bridge stopped", str(msg), "press = start bridge")
        time.sleep(2)

    def camera(self):
        """Camera page (camview.py): the tracked person, a few pictures a second, until a BOOT
        press (back) or hold (returned: the caller asks to stop the bridge), or camera_s s."""
        self.clear_presses()
        self.step, self.detail = "camera", ""
        print("autostart: camera page on", flush=True)
        self.cam.start_view()
        self.screen.set_page("cam")
        end = time.monotonic() + self.camera_s
        p = None
        try:
            while p is None and time.monotonic() < end:
                p = self.wait_press(0.5)
        finally:
            self.cam.stop_view()
            self.screen.set_page("ctl")
            print(f"autostart: camera page off ({self.screen.cam_sent} pictures sent)", flush=True)
        return p

    def monitor(self):
        while True:
            st = self.svc.status()
            ai, br = st["ai"], st["bridge"]
            lines = [f"AI: {ai['state']}",
                     "Bridge: " + ("running" if br["running"] else "stopped")]
            if br["running"]:
                lines.insert(0, f"Playing: {self.playing() or '-'}")
            if self.job.running():
                lines.append(f"job: {self.job.name}")
            if br["running"]:
                self.say("running", "System running", "\n".join(lines),
                         "press = camera    hold = stop the bridge" if self.cam else "hold = stop the bridge")
                p = self.wait_press(1)
                if p == "short" and self.cam:
                    if self.camera() == "long" and self.svc.status()["bridge"]["running"]:
                        self.ask_stop_bridge()
                elif p == "long":
                    self.ask_stop_bridge()
                continue
            if not self.auto and not self.stopped_here:
                self.say("ready", "Control ready", "\n".join(lines))
                time.sleep(1)
                continue
            self.say("stopped", "Bridge stopped", "\n".join(lines), "press = start bridge")
            self.clear_presses()
            if self.wait_press(2) == "short":
                try:
                    if self.job.running():
                        raise RuntimeError(f"job '{self.job.name}' is running")
                    self.start_bridge(self.sink)
                except (RuntimeError, ValueError) as e:
                    self.say("stopped", "Bridge did not start", str(e))
                    time.sleep(3)

    def run(self):
        try:
            if not self.auto:
                return self.monitor()
            if self.svc.status()["bridge"]["running"]:
                self.say("running", "System running", "the bridge was already running: no check")
                return self.monitor()
            found = {}
            while True:
                res = self.can_check()
                if res is not None:
                    found = {b: r["found"] for b, r in res["buses"].items()}
                if res is not None and res["ok"]:
                    self.say("can check", "CAN OK", self.summary(res))
                    time.sleep(2)
                    break
                self.say("can check", "CAN problem", self.summary(res),
                         f"press = check again    hold = go on ({int(self.retry_s)} s: again)")
                self.clear_presses()
                if self.wait_press(self.retry_s) == "long":
                    break
            if any(found.values()):
                n = sum(len(v) for v in found.values())
                self.clear_presses()
                end = time.monotonic() + self.ask_timeout
                p = None
                while p is None and time.monotonic() < end:
                    left = max(0.0, end - time.monotonic())
                    self.say("ask", "Calibrate all motors?",
                             "\n".join(f"{Ring(b)}: {len(v)} motors" for b, v in found.items() if v),
                             ASK_HINT, bar=left / self.ask_timeout, bar_text=f"{int(left + 0.99)} s")
                    p = self.wait_press(0.25)
                if p != "long":                     # press or no answer = yes
                    self.calibrate(found)
            self.start_system()
            self.monitor()
        except Exception as e:                       # keep the web page alive, say it on the screen
            self.say("error", "Autostart error", f"{type(e).__name__}: {e}")
            raise
