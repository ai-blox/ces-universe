# Axelera pose + hands + smile streamer (RK3588 + Metis)
## axelera byug
DISPLAY=:0 xhost +local:
##
Headless app for the device in `info.txt`. Body pose runs on the **Axelera Metis** (Voyager SDK);
hand landmarks (21 pts/hand) and a smile score run on the **RK3588 NPU** (one NPU core per camera).
Prints one JSON line per frame on stdout and serves a browser viewer on port 8080.

## Layout

| Path | What |
|---|---|
| `pose_json_stream.py` | main app (inference loop, per-camera workers, HTTP server + viewer) |
| `hand_landmarks.py` | hand crop from wrist/elbow + MediaPipe hand-landmark model |
| `face_smile.py` | face crop from eyes/nose + FER+ smile (happiness) score |
| `npu_helper.py` | RK3588 NPU helper process (rknn-toolkit-lite2), one per camera |
| `hand_models/` | models + `lib/librknnrt.so` (2.5.0) + `pylib/` (rknn-toolkit-lite2 2.5.0, ruamel.yaml) |
| `hand_models/compile_test*` | failed attempt to compile the hand model for Metis (quantizer rejects an op) |
| `tools/rknn/` | ONNX -> RKNN conversion (run on an x86 PC, Python 3.12, `pip install rknn-toolkit2 "setuptools<70"`) |
| `tools/debug/` | on-device scripts that dump hand/face crops and hand-hit statistics |
| `tools/dev/` | latency client, headless-Chrome viewer check, benchmarks, NPU tests |
| `motor/` | RMD-L-4015 motor over CAN (setup, limits, tuning, hand control): see `motor/README.md` |
| `control/` | **main page** (http://192.168.7.137:8070/): services (AI, simulator, bridge, mapper), health check, init, manual drive: see `control/README.md` |
| `event_bridge/` | AI events -> effects -> motors, debug page, mapper (motors + DMX lights) |
| `light_bulbs/` | DMX RGB lights (`/dev/dmx`): list, set colour, find |

## Deploy to the device

```bash
H=root@192.168.7.137 C=c50ad220ab59 D=/home/ubuntu/voyager-sdk
tar czf /tmp/app.tgz pose_json_stream.py hand_landmarks.py face_smile.py npu_helper.py hand_models
sshpass -p '<pwd>' scp /tmp/app.tgz $H:/tmp/
sshpass -p '<pwd>' ssh $H "docker cp /tmp/app.tgz $C:/tmp/ && docker exec $C tar xzf /tmp/app.tgz -C $D"
```

## Metis models: pose + objects + depth

By default the app runs the parallel network `pose-dets-depth` (`models/pose-dets-depth.yaml`):
`yolo26spose-coco-onnx` (pose), `yolo26s-coco-onnx` (80 COCO classes) and
`fastdepth-nyudepthv2-onnx` (monocular depth, 224x224, metres), 1 AIPU core each, all on the
full frame. One camera at 640x480 runs at 30 fps. `--network pose-det-depth` uses yolo26n instead
(same fps, but on our lab scene it found almost nothing where yolo26s finds chairs and the screen).

It reuses the single-model builds (compiled for 1 core), so nothing is recompiled. Install / reinstall:

```bash
# each model must have been run once on its own first (e.g. ./inference.py yolo26n-coco-onnx usb:0)
N=pose-dets-depth
scp models/$N.yaml tools/metis/link_builds.sh root@192.168.7.137:/tmp/
ssh root@192.168.7.137 "docker cp /tmp/$N.yaml Voyager-SDK:/tmp/ && docker cp /tmp/link_builds.sh Voyager-SDK:/tmp/ && docker exec Voyager-SDK bash /tmp/link_builds.sh $N"
```

JSON additions: `objects` (`label`, `class_id`, `score`, `box`, `depth_m`), `depth`
(`size`, `min_m`, `max_m`, `center_m`) and `depth_m` per person (median depth of the box centre).
FastDepth was trained indoors (NYU, up to ~10 m); its distances are rough and relative.
Flags: `--det-min-score`, `--no-det-persons`, `--depth-max` (m mapped to 255 in the viewer image),
`--network yolo26spose-coco-onnx` to go back to pose only.
Viewer: camera view with dashed object boxes + distances, and a depth view (near = red, far = blue,
hover for the distance at the cursor); "objects", "objects: persons" and "depth" checkboxes.

## Autostart at boot

`tools/autostart/axelera-autostart.service` (installed in `/etc/systemd/system/`, enabled) runs
`/etc/axelera/axelera-autostart.sh` (`/usr` is read-only on the board): `xhost +local:` as `antelao`,
`docker start Voyager-SDK` (or `start_axelera.py ... --detach` if the container does not exist), then
`pose_json_stream.py --sources usb:0:640x480@30 --min-score 0.4 --port 8080 --quiet` in the container.
Logs: `journalctl -u axelera-autostart -f`. Stop it before running the app by hand (port 8080):
`systemctl stop axelera-autostart`. Disable: `systemctl disable --now axelera-autostart`.

## Run (inside the container)

```bash
docker exec -ti c50ad220ab59 /bin/bash
source venv/bin/activate
python pose_json_stream.py --stats 5      # viewer: http://192.168.7.137:8080/
```

Useful flags: `--sources ...`, `--video-scale`, `--no-drop-late`, `--no-hands`, `--no-smile`, `--no-npu` (CPU fallback),
`--no-low-latency`, `--quiet`, `--port 0`, `--min-score`, `--hand-min-score`.

## Hand open/close monitor (runs on the PC)

```bash
python3 hand_open.py            # --url http://192.168.7.137:8080  --cams 0  --rate 5
```
Reads `/meta` (standard library only) and prints per hand: openness 0-100% (average of index..pinky
bend from the 3D landmarks), OPEN / PARTIAL / CLOSED, and per-finger values (thumb shown, not counted).
Only hands whose palm/back faces the camera are evaluated (knuckle width / palm length >= `--min-spread`
0.45, palm >= `--min-palm` 15 px); side-on hands print "side-on ... not evaluated" (`--show-all` to evaluate anyway).

## Performance / latency

Measured with 3 cameras, people in view, viewer connected (video on):

| | latency (camera frame -> browser) | fps |
|---|---|---|
| before | ~500 ms | ~10 |
| now | 20-60 ms | 26-30 |

What matters:
- `--drop-late` (default on): patches the SDK's final `appsink` to `drop=True`. Without it, any slowness
  in Python stalls the whole GStreamer pipeline and frames age in the camera buffers (400-500 ms).
- **CPU/DDR governor `performance`**: installed on the host as `performance-governor.service`
  (enabled at boot). With the default `schedutil`, NPU calls take 20-36 ms instead of 5-10 ms.
  Undo: `systemctl disable --now performance-governor` (restores schedutil / dmc_ondemand).
- Viewer video is 320x240 JPEG (`--video-scale 0.5`) and can be switched off in the viewer
  ("video" checkbox) -> only keypoints are sent, no JPEG encoding at all.
- `--stats 5` prints per-camera fps and a latency breakdown
  (pipeline / sdk-queue / worker-wait / worker) to stderr.

## Known issues

- Camera `usb:4` (C930e on USB 1-1.3.2) dropped off the bus with `-71` errors; check cable/hub/power.
- `--frame-rate` (pacing video files) triggers an SDK `inplace_addstreamid` abort at shutdown.
