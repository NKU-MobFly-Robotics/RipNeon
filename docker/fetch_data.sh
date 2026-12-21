#!/bin/bash
# Download the authors' KITTI 04 bag (kitti_04.zip, 402 MB, Google Drive) and unzip it into <data> (default ./data).
set -eu
DATA="${1:-./data}"
mkdir -p "$DATA"
curl -L -C - -o "$DATA/kitti_04.zip" \
    "https://drive.usercontent.google.com/download?id=19DhuliLytyWE1muJtT8tGTMrPKFXkaYb&export=download&confirm=t"
unzip -o "$DATA/kitti_04.zip" -d "$DATA"
ls -l "$DATA/kitti_04.bag"
