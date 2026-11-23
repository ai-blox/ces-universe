#!/bin/bash
# Run inside the Voyager SDK container. Installs a parallel network YAML copied to /tmp and points its
# build directory at the already-compiled single-model builds (1 AIPU core each): nothing is recompiled.
#   bash /tmp/link_builds.sh                     # pose-det-depth   (yolo26n detection)
#   bash /tmp/link_builds.sh pose-dets-depth     # yolo26s detection
# Prerequisite: each model deployed once on its own, e.g. ./deploy.py yolo26s-coco-onnx --aipu-cores 1
set -e
cd /home/ubuntu/voyager-sdk
NET=${1:-pose-det-depth}
mkdir -p ax_models/custom build/$NET
cp /tmp/$NET.yaml ax_models/custom/$NET.yaml
for m in $(sed -n '/^models:/,/^datasets:/p' ax_models/custom/$NET.yaml | grep -oE '^  [a-z0-9.-]+:' | tr -d ' :'); do
    [ -f build/$m/$m/1/model.json ] || { echo "missing build/$m/$m/1 (deploy the model alone first)"; exit 1; }
    ln -sfn ../$m/$m build/$NET/$m
done
ls -l build/$NET
