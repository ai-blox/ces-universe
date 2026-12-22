# Axelera installation: user manual

How to start and use the installation: the small screen, the web pages, and finding a failed motor.
As of 2026-12-22.

- [Overview](#overview)
- [The small screen](#the-small-screen)
- [The web pages](#the-web-pages)
- [Everyday use and troubleshooting](#everyday-use-and-troubleshooting)
- [Debugging: finding a failed motor](#debugging-finding-a-failed-motor)

## Overview

Switch the box on and the installation starts by itself: the small screen walks through a motor check, offers a calibration, then starts the animations. You only press the **BOOT** button on the screen when it asks.

The installation has four parts:

- **The motors**: the spheres on the outer ring (CAN bus *can0*) and on the two inner rings (*can1*).
- **The light bulbs**: DMX bulbs that change colour with the animations.
- **The camera and the AI**: they see the people in front and their pose, hands and distance. Anyone further than 4 m is ignored.
- **The event bridge**: it turns what the AI sees into motor moves and light effects. While it runs, the system is "playing".

### How to connect a laptop

Everything is controlled from the small screen or from a web browser. The small screen always shows the two addresses of the box.

| Connection | Laptop setting | Open in the browser |
| --- | --- | --- |
| Laptop port (cable straight into the box) | Fixed IP 10.42.0.10, mask 255.255.255.0, no gateway | http://10.42.0.100:8070/ |
| Venue network (eth0) | Automatic (DHCP) | http://&lt;eth0 address shown on the screen&gt;:8070/ |

The laptop port always has the address 10.42.0.100, whatever network the box is on. The pages have no login: use them on a local network only.

## The small screen

The small screen on the box shows what the system is doing and asks you the few questions it needs; you answer with the **BOOT** button next to it. The top band always shows the two network ports: eth0 (venue network) and eth1 (laptop port, always 10.42.0.100), each with UP or DOWN.

| Button | Means |
| --- | --- |
| Short press | Yes, go, next page |
| Hold 1.5 s | No, cancel, stop |
| No answer | What the hint at the bottom says, for example "wait = YES" |

The hint at the bottom of each page always says what the button does on that page. While you hold the button, the hint turns white.

The screen pictures in this manual are drawn from the screen's own layout and texts; the camera page uses a frame from a real recording.

### Starting up

Switch the box on. After about a minute the screen takes you through these pages.

1. **Checking CAN**: the box checks that every motor answers on both buses (outer ring and two inner rings), with no duplicate IDs and no lost messages. Takes about 20 seconds.
2. **CAN OK**: the box moves on by itself. If it shows **CAN problem**, see [Troubleshooting](#everyday-use-and-troubleshooting).
3. **Calibrate all motors?**: press, or just wait 20 seconds, for yes. Hold for no, for example when the motors were calibrated earlier that day. The bar counts down.
4. **Outer ring: to the bottom**: the motors of that ring are switched off. Pull every sphere of the ring down by hand, then press to go on. Hold to cancel.
5. **Zeroing** and **Moving up**: every motor is zeroed at the bottom, then climbs to its top one after the other. The screen shows which motor, its angle and current, and a progress bar. Keep hands away from the motors.
6. Steps 4 and 5 repeat for the two inner rings.
7. **System running**: the animations start. The screen shows what is playing.

![Checking CAN](img/s1_can_check.png)

*Step 1: the CAN check.*

![Calibrate all motors?](img/s2_calibrate_ask.png)

*Step 3: the bar counts down; no answer means yes.*

![Outer ring: to the bottom](img/s3_to_bottom.png)

*Step 4: pull the spheres down by hand, then press.*

![Moving up: outer ring](img/s5_moving_up.png)

*Step 5: each motor climbs to its top in turn.*

If you answered no at step 3, the box goes straight to step 7.

### While it runs

The **System running** page shows the animation playing now (for example *hand play*, *follow person* or *idle*), whether the AI is active and whether the bridge is running.

- **Press** to see the camera page.
- **Hold** to stop the animations.

![System running](img/s6_running.png)

### Camera page

The camera page shows what the AI sees, about three pictures a second. The person the installation follows is in a thick yellow box with their skeleton and a label like *P0*; other people are in grey. On the right: who is followed, how many people are in view, their distance and what is playing. People further than 4 m are ignored.

Press to go back. Hold to stop the animations. The page goes back by itself after 5 minutes.

![Camera page](img/s10_camera.png)

*The followed person (P0, 2.1 m) in yellow; a bystander (P1) in grey.*

### Stopping and restarting the animations

1. On the running page or the camera page, **hold** the button.
2. The screen asks **Stop the event bridge?** and counts down 8 seconds. **Press** to stop. Wait to keep it running.
3. The motors stop where they are and the lights go off. The AI keeps running, and no check or calibration runs again.
4. The screen shows **Bridge stopped**. **Press** to start the animations again.

![Stop the event bridge?](img/s7_confirm_stop.png)

![Bridge stopped](img/s8_stopped.png)

## The web pages

The control page (port 8070) is the one to open: it starts and stops everything else and links to the other pages. Replace the address below with the eth0 address when you are on the venue network.

| Page | Address | Use it to |
| --- | --- | --- |
| Installation control | http://10.42.0.100:8070/ | Start and stop parts, check and calibrate motors, set the direction |
| AI viewer | http://10.42.0.100:8080/ | See what the camera and the AI see |
| Event bridge | http://10.42.0.100:8090/ | See what is detected and playing, switch animations on or off, record |
| Simulator | http://10.42.0.100:8000/ | See all 48 spheres in 3D, without moving the real ones |
| Mapper | http://10.42.0.100:8091/ | Setup only: tell the system which motor and bulb sit at each place |

The event bridge, simulator and mapper pages only open while that part runs; start it from the control page first.

### Installation control (port 8070)

The header shows whether the small screen is connected and what the autostart is doing. Links to the other pages sit next to the title.

**Services** starts and stops the four parts. Each row has Start, Stop, a log and a link to its page.

- **AI**: starts by itself at power-on. Stop and Start restart it.
- **Event bridge**: the animations. Pick where it sends its moves before Start: *motors* (the real installation), *both* (real motors and the simulator) or *simulator* (nothing real moves).
- **Simulator**: start it before a bridge with *both* or *simulator*.
- **Mapper**: never run it while the bridge runs.

![Services](img/ctl_services.png)

**Health check** asks every motor for its state without moving anything; the result appears in the Console. **All to bottom** moves every motor down.

**Init motors** is the calibration from the small screen, for chosen motors only.

1. Press **Scan buses**, then tick the motors (or *all can0* / *all can1*).
2. Press **Start init**. The selected motors switch off.
3. Move them all down by hand, then press **Enter** in the Console.
4. They climb one after the other. **q** stops after the current motor; **Ctrl+C** stops at once.

The defaults are 350 dps, a hit at 1.2 A, and 45° top and bottom margins. Health check, init and the bridge cannot run at the same time; the page refuses and says why.

![Health check and Init motors](img/ctl_health_init.png)

**Direction** makes the spheres point at the person.

- **zero**: turns every angle by this much. Use the ±1 / ±5 / ±15 buttons, or stand in front, raise one hand, and press **Zero from my hand**.
- **mirror left / right**: tick it if the spheres move the opposite way from the person.
- **correction left × / right ×**: when you walk to one side and the spheres lag behind you, raise that side's factor; if they overshoot, lower it. **Reset (1, 1)** removes the correction.

Changes apply to the running bridge within a second and are kept after a restart. The live line under the buttons shows where the person is in the picture and the angle used.

![Direction](img/ctl_direction.png)

**LED strip** sets a colour on a range of LEDs, or all on and all off.

### AI viewer (port 8080)

The AI viewer shows the camera picture with every detected person, hand and object, and the depth picture next to it. The tick boxes at the top only change what is drawn; they do not change what the installation does. The first line on the picture shows the frame rate and how many people and hands are in view.

![AI viewer](img/web_ai.png)

*Camera picture with detected objects and their distance; depth picture on the right.*

### Event bridge (port 8090)

The event bridge page shows what the installation sees, decides and plays, live. The top bar shows the frame rate and the animation playing now.

- **Camera & tracking**: the person being followed is in yellow, others in grey. The two bars on the right are the left and right hand heights.
- **Conditions**: what is detected now (person, hand up, wave, finger gun…). Untick one to ignore it.
- **Rules**: which animation answers which condition, its priority and its status (*PLAYING*, *waiting*, *disabled*). Untick a rule to switch that animation off. **Enable all** switches on every rule, including the ones off by default (someone arrives, smile, middle finger, phone shown).
- **Motors (top view)**: the rings seen from above; brighter means higher. The arrows point to the person and the hands.
- **Tracked values**: the raw numbers behind the conditions.
- **Event log**: what happened, newest first.

Ticks on this page last until the bridge restarts. For a permanent change, ask for the configuration to be changed.

**Recording**: type a name and press **Record**, do your moves in front of the camera, then press **Stop**. The video, the AI data and the motor moves are saved together, to make new animations from.

![Event bridge page](img/web_bridge.png)

*Hand play running on a recording, with the camera video turned off.*

### Simulator (port 8000)

The simulator shows all 48 spheres in 3D: blue inner ring, orange middle ring, purple outer ring. With the bridge on *both* or *simulator*, they move like the real ones. **3D / Top / Side** change the view. **All up / All middle / All down** and **Wave demo** only move the simulated spheres.

![Simulator](img/web_sim.png)

### Mapper (port 8091)

The mapper is used once, when motors or bulbs are installed or swapped. It says which motor (bus and ID) and which DMX bulb sit at each place on the rings. Click a place, type the motor ID or the bulb address, check with **Wiggle** (moves that motor 10 mm and back) or **Blink** (red, green, blue, white), then **Save**. Restart the bridge afterwards. Stop the bridge before using it.

![Mapper](img/web_mapper.png)

*Each circle is a place on the rings: the motor ID inside, the bulb address under it.*

## Everyday use and troubleshooting

| I want to… | Do this |
| --- | --- |
| Start the day | Switch the box on, pull the spheres down when the screen asks, wait for **System running** |
| Restart without calibrating | Hold the button when the screen asks **Calibrate all motors?** |
| Pause the animations | Hold the button on the running page, then press |
| Resume | Press on the **Bridge stopped** page |
| See what the camera sees | Press on the running page, or open the AI viewer |
| Turn one animation off for now | Untick its rule on the event bridge page |
| Fix the pointing direction | Control page, Direction section |
| Switch off at the end of the day | Pause the animations first, so the motors stop, then switch off |

| The screen shows… | Do this |
| --- | --- |
| **CAN problem** | It names the motor or bus. Check the cable and power of that ring, then press to check again. Holding goes on without that motor. It checks again by itself every 30 s. To find where the motor hangs, see [Debugging](#debugging-finding-a-failed-motor) |
| **Motor N failed** during calibration | Press to go on with the next motor, hold to stop. Look at the Console on the control page for the reason |
| **Bridge did not start** | Press to retry. If it fails again, check that no health check or init runs on the control page |
| Nothing but the AI BLOX logo | The box is not talking to the screen yet. Wait a minute after power-on; if it stays, restart the box |
| eth1 **DOWN** | No laptop cable in the laptop port |

| The installation… | Do this |
| --- | --- |
| Follows someone in the background | People further than 4 m are ignored; a closer bystander can still be picked. The camera page shows who is followed |
| Points the wrong way | Control page, Direction: zero, mirror, or the left and right corrections |
| Does not react at all | Event bridge page: is the frame rate above zero and the person condition ON? If not, restart the AI from the control page |

## Debugging: finding a failed motor

When a motor fails, the system gives its bus and ID, but not where it hangs. The mapper makes the bulb at that motor's place blink, so you can find it on the rings.

### 1. Note the bus and ID

The ID of the failed motor appears in three places:

- **The small screen**: the **CAN problem** page names it, for example *Two inner rings: lost id15 2/100*.
- **During calibration**: the screen shows **Motor N failed**.
- **The Console on the control page**: after a CAN check or health check, a line like `can1: lost id15 2/100`.

The outer ring is bus **can0**; the two inner rings are bus **can1**. The same ID exists on both buses, so note the bus too.

### 2. Stop the animations

The mapper must never run while the bridge drives the motors. Stop the bridge first, in either of these ways:

- **On the small screen**: hold the button, then press.
- **On the control page**: under Services, press **Stop** on the Event bridge row.

### 3. Start the mapper

On the control page (http://10.42.0.100:8070/), under Services, press **Start** on the **Mapper** row. Then open the mapper with the **:8091** link on that row, or go to http://10.42.0.100:8091/.

### 4. Find the place and blink its bulb

The mapper shows every place on the rings from above, like the picture in the [Mapper](#mapper-port-8091) section.

- Each circle is one place. The number inside is the motor ID. Circles on the inner rings also say **can1**; circles on the outer ring are can0.
- The small orange number under a circle is the DMX address of the bulb at that place.

1. Find the circle with the failed ID on the right bus, for example **can1 15**, and click it. The panel on the right shows the place, and its DMX address is filled in.
2. Press **Blink**, or the **L** key. The bulb at that place flashes red, green, blue, then white.
3. Look at the installation: the flashing sphere is the failed motor. Check its cable, connector and power.
4. Optional, outer ring only: **Wiggle** (or **W**) moves the motor 10 mm up and back. If it moves, it answers again. The mapper started from the control page only talks to the outer ring's motors, so Wiggle does not work for can1.

Do not press **Save**, **Assign** or drag circles: that changes which motor the system thinks is at each place. Only Blink and Wiggle are safe for debugging.

### 5. Back to normal

1. On the control page, press **Stop** on the Mapper row.
2. Run a **Health check** on the control page and check the Console: the motor should no longer lose replies.
3. Start the animations: press **Start** on the Event bridge row with sink *motors*, or press the button on the small screen's **Bridge stopped** page.
