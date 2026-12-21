#!/bin/bash
# Headless RIPNEON demo on the authors' KITTI 04 bag: two mapping runs (upstream 17x17x5 local working set and a
# 33x33x5 one), then docker/analyze.py prints the metrics and "[demo] RESULT: PASS|FAIL".
set -u
source /catkin_ws/devel/setup.bash

BAG="${RIPNEON_BAG:-/data/kitti_04.bag}"
RATE="${RATE:-0.5}"
OUT="${RIPNEON_OUT:-$(mktemp -d)}"
CFG="$(rospack find Test)/resource/pbmap_kitti04.yaml"
COLOR="$(rospack find RipNeon)/color/Paranoid.yaml"
export ROS_MASTER_URI="http://localhost:${ROS_PORT:-11311}"

if [ ! -f "$BAG" ]; then
    echo "[demo] bag $BAG not found: mount the folder holding kitti_04.bag at /data (see docker/fetch_data.sh)"
    echo "[demo] RESULT: FAIL"
    exit 1
fi
echo "[demo] bag=$BAG rate=$RATE out=$OUT cpus=$(nproc)"

roscore -p "${ROS_PORT:-11311}" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for _ in $(seq 1 60); do rosparam list > /dev/null 2>&1 && break; sleep 0.5; done
rosparam set /use_sim_time true

run_map() {  # $1 = run name, $2 = local blocks in x and y
    local name="$1" nxy="$2" dir="$OUT/$1"
    mkdir -p "$dir/map" "$dir/stat"
    : > "$dir/node.log"
    rosparam delete /pbmap_test > /dev/null 2>&1
    rosparam load "$COLOR" /pbmap_test
    rosparam load "$CFG" /pbmap_test
    rosparam set /pbmap_test/PointBlock/Path "$dir/map"
    rosparam set /pbmap_test/Computation/dir "$dir/stat"
    rosparam set /pbmap_test/PointBlock/show_voxel false
    rosparam set /pbmap_test/PointBlock/show_frontier false
    rosparam set /pbmap_test/PointBlock/LocalBlockNumX "$nxy"
    rosparam set /pbmap_test/PointBlock/LocalBlockNumY "$nxy"
    echo "[demo] run $name: LocalBlockNum ${nxy}x${nxy}x$(rosparam get /pbmap_test/PointBlock/LocalBlockNumZ)," \
         "sensor_max_range $(rosparam get /pbmap_test/PointBlock/sensor_max_range) m," \
         "resolution $(rosparam get /pbmap_test/PointBlock/resolution) m"

    "$(catkin_find Test pbmap_test --first-only)" __name:=pbmap_test \
        /pcl:=/velodyne_points /odom:=/odometry_gt /pcl2:=/velodyne_points /pose:=/gt_pose \
        > "$dir/node.log" 2>&1 &
    local node=$!
    for _ in $(seq 1 60); do grep -q "stat_lowbd_" "$dir/node.log" && break; sleep 0.5; done

    local t0=$SECONDS
    rosbag play --clock -q -d 2 -r "$RATE" "$BAG" --topics /velodyne_points /gt_pose > "$dir/play.log" 2>&1
    # let the node drain its queue: stop when the processed-scan count is stable for 5 s
    local prev=-1 cur
    for _ in $(seq 1 600); do
        cur=$(grep -c "^pt num:" "$dir/node.log")
        [ "$cur" = "$prev" ] && break
        prev=$cur; sleep 5
    done
    echo "[demo] run $name: bag played and processed in $((SECONDS - t0)) s"
    grep -E "VmHWM|VmRSS" "/proc/$node/status" > "$dir/proc_status.txt" 2>/dev/null
    kill -INT "$node"
    wait "$node"
    echo "[demo] run $name: node exit code $?"
}

run_map small 17
run_map large 33

kill -INT "$CORE"; wait "$CORE" 2>/dev/null

python3 "$(rospack find Test)/../docker/analyze.py" "$OUT"
