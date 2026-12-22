#!/bin/bash
# Boot autostart for the Axelera pose streamer (run by axelera-autostart.service as root).
#  1. wait for the X display (Xwayland under weston) and allow local clients
#     (replaces: su antelao; DISPLAY=:0 xhost +local:)
#  2. start the Voyager SDK container. start_axelera.py only attaches an interactive shell to an
#     existing container (docker exec -it / docker start -ai), which cannot run from systemd, so:
#     existing container -> docker start; missing -> start_axelera.py --detach creates it.
#  3. run pose_json_stream.py inside the container (foreground, so systemd restarts it if it dies)
set -u

DESKTOP_USER=antelao
CONTAINER=Voyager-SDK
VERSION=1.6.1
APP_DIR=/home/ubuntu/voyager-sdk            # inside the container
# The camera is mounted upside down: the SDK turns its picture 180 deg right after the camera
# (GStreamer videoflip, "rotate180:" source prefix), before pose / objects / depth, so every model,
# the boxes, the angles, the recordings and the viewers get an upright picture. "" = no rotation;
# also rotate90:, rotate270:, horizontalflip:, verticalflip: (Voyager SDK source preprocessing).
CAMERA_ROTATE="rotate180:"
CAMERA="${CAMERA_ROTATE}usb:0:640x480@30"
APP_CMD="python pose_json_stream.py --sources $CAMERA --min-score 0.4 --port 8080 --quiet"

# 1. xhost (retry up to ~2 min until weston/Xwayland is up)
xok=0
for i in $(seq 1 60); do
    if runuser -u "$DESKTOP_USER" -- env DISPLAY=:0 xhost +local: >/dev/null 2>&1; then
        echo "xhost +local: done"; xok=1; break
    fi
    sleep 2
done
[ "$xok" = 1 ] || echo "WARNING: xhost +local: failed (X not up?), continuing anyway"

# 2. container
if docker inspect "$CONTAINER" >/dev/null 2>&1; then
    docker start "$CONTAINER" >/dev/null || exit 1
else
    cd "/home/$DESKTOP_USER" && \
        python3 start_axelera.py start --container-name "$CONTAINER" --version "$VERSION" --detach </dev/null
fi
for i in $(seq 1 30); do
    [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = true ] && break
    sleep 2
done
echo "container $CONTAINER running"

# 3. app (stop any copy left over from a previous run first; port 8080 must be free)
docker exec "$CONTAINER" pkill -INT -f pose_json_stream.py >/dev/null 2>&1 && sleep 3
exec docker exec "$CONTAINER" bash -c "cd $APP_DIR && source venv/bin/activate && exec $APP_CMD"
