# Axelera pose + hands + smile streamer (RK3588 + Metis)

Runs on the device at `192.168.7.137` (see `info.txt`):
- body pose, objects and depth on the **Axelera Metis** (Voyager SDK)
- hand landmarks and a smile score on the **RK3588 NPU** (one NPU core per camera)

Prints one JSON line per frame and serves a viewer at http://192.168.7.137:8080/.
The control page is at http://192.168.7.137:8070/ (see `control/README.md`).
**User manual** (starting and using the installation, small screen, web pages, finding a failed motor):
[`docs/manual/MANUAL.md`](docs/manual/MANUAL.md).

## Layout

| Path | What |
|---|---|
| `pose_json_stream.py` | main app: inference loop, per-camera workers, HTTP server + viewer |
| `hand_landmarks.py`, `face_smile.py` | hand landmarks and smile score |
| `npu_helper.py` | RK3588 NPU helper process, one per camera |
| `hand_models/` | RKNN/ONNX models, `librknnrt.so` and the rknn-toolkit-lite2 Python libs |
| `models/` | Metis network definitions (`pose-dets-depth`, `pose-det-depth`) |
| `hand_open.py` | hand open/close monitor (runs on the PC, reads `/meta`) |
| `control/` | main control page: services, health check, motor init, manual drive |
| `event_bridge/` | AI events -> effects -> motors and lights |
| `motor/` | RMD motors over CAN (see `motor/README.md`) |
| `motor-simulator/` | 3D motor simulator |
| `light_bulbs/`, `led_strip/` | DMX lights and LED strip |
| `docs/manual/` | user manual with screenshots (`img/`) |
| `tools/` | autostart service, performance governor, Metis link script, ONNX -> RKNN conversion |

## Deploy

```bash
H=root@192.168.7.137 C=c50ad220ab59 D=/home/ubuntu/voyager-sdk
tar czf /tmp/app.tgz pose_json_stream.py hand_landmarks.py face_smile.py npu_helper.py hand_models
scp /tmp/app.tgz $H:/tmp/
ssh $H "docker cp /tmp/app.tgz $C:/tmp/ && docker exec $C tar xzf /tmp/app.tgz -C $D"
```

## Run

The app starts at boot (`tools/autostart/axelera-autostart.service`). To run it by hand:

```bash
systemctl stop axelera-autostart        # frees port 8080
DISPLAY=:0 xhost +local:
docker exec -ti c50ad220ab59 /bin/bash
source venv/bin/activate
python pose_json_stream.py --stats 5
```

Logs of the autostart service: `journalctl -u axelera-autostart -f`.

Useful flags: `--sources`, `--network`, `--min-score`, `--no-hands`, `--no-smile`, `--no-npu`,
`--video-scale`, `--quiet`, `--stats N`.

## Metis network

Default network: `pose-dets-depth` (yolo26s pose + yolo26s COCO objects + FastDepth), 1 AIPU core each,
30 fps with one 640x480 camera. It reuses the single-model builds. Install it with:

```bash
N=pose-dets-depth
scp models/$N.yaml tools/metis/link_builds.sh root@192.168.7.137:/tmp/
ssh root@192.168.7.137 "docker cp /tmp/$N.yaml Voyager-SDK:/tmp/ && docker cp /tmp/link_builds.sh Voyager-SDK:/tmp/ && docker exec Voyager-SDK bash /tmp/link_builds.sh $N"
```

Run each model on its own once first (e.g. `./inference.py yolo26s-coco-onnx usb:0`).

## Performance notes

- `--drop-late` (on by default) keeps latency at 20-60 ms; without it frames pile up (~500 ms).
- The host needs the `performance` CPU/DDR governor (`tools/performance-governor.service`);
  otherwise NPU calls take 20-36 ms instead of 5-10 ms.
