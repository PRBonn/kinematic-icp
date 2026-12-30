#!/usr/bin/env bash
# Short demo: authors' offline node on the sample bag (3D and 2D) and a check of the point times.
# DATA_DIR and RESULT_DIR can be set; the defaults are the mounted folders of the image.
# The accuracy is not checked here, see docker/REPLICATION_LOG.md.
set -eo pipefail
DATA_DIR="${DATA_DIR:-/data}"
RESULT_DIR="${RESULT_DIR:-/results}"
HERE="$(cd "$(dirname "$0")" && pwd)"
NAME=2024-08-23-11-05-41_0_clipped
BAG="$DATA_DIR/$NAME.mcap"
SHA256=b56423a3fe5da3b3e9af26e598f5349fb9b81f6742c9e0fead43c9cef44755f4
SCANS_3D=1226
SCANS_2D=4907
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

if ! echo "$SHA256  $BAG" | sha256sum --check --status 2>/dev/null; then
    echo "[demo] downloading the sample bag (780 MB)"
    curl --fail --silent --show-error --location --retry 5 --continue-at - --output "$BAG" \
        "https://www.ipb.uni-bonn.de/html/projects/kinematic-icp/$NAME.mcap"
    echo "$SHA256  $BAG" | sha256sum --check --quiet
fi

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source /ws/install/setup.bash

save() { # <tag>
    cp "$WORK/$1/${NAME}_kinematic_icp_poses_tum.txt" "$RESULT_DIR/node_$1.txt"
    echo "[demo] offline node, $1: $(wc -l <"$RESULT_DIR/node_$1.txt") poses"
}
run_launch() { # <tag> <topic> <use_2d_lidar>
    mkdir -p "$WORK/$1"
    timeout 900 ros2 launch kinematic_icp offline_node.launch.py lidar_topic:="$2" use_2d_lidar:="$3" \
        bag_filename:="$BAG" output_dir:="$WORK/$1" >"$RESULT_DIR/node_$1.log" 2>&1
    save "$1"
}
run_launch 3d /lidar_points false
run_launch 2d /front_scan true

# Same node and configuration, but without deskewing (the launch file has no argument for it)
mkdir -p "$WORK/3d_no_deskew"
timeout 900 ros2 run kinematic_icp kinematic_icp_offline_node --ros-args \
    --params-file "$(ros2 pkg prefix --share kinematic_icp)/config/kinematic_icp_ros.yaml" \
    -p deskew:=false -p max_num_threads:=0 -p use_sim_time:=true \
    -p lidar_topic:=/lidar_points -p use_2d_lidar:=false \
    -p lidar_odom_frame:=odom_lidar -p wheel_odom_frame:=odom -p base_frame:=base_footprint \
    -p publish_odom_tf:=true -p invert_odom_tf:=true \
    -p bag_filename:="$BAG" -p output_dir:="$WORK/3d_no_deskew" >"$RESULT_DIR/node_3d_no_deskew.log" 2>&1
save 3d_no_deskew
echo "[demo] deskew true against false: $(python3 "$HERE/compare_poses.py" "$RESULT_DIR/node_3d.txt" "$RESULT_DIR/node_3d_no_deskew.txt")"

times=FAIL
if check_timestamps "$BAG" /lidar_points /front_scan >"$RESULT_DIR/timestamps.txt"; then times=ok; fi
cat "$RESULT_DIR/timestamps.txt"

poses_3d=$(wc -l <"$RESULT_DIR/node_3d.txt")
poses_2d=$(wc -l <"$RESULT_DIR/node_2d.txt")
result=PASS
report() { # <ok or FAIL> <text>
    echo "[demo] check $1: $2"
    if [ "$1" != ok ]; then result=FAIL; fi
}
report "$([ "$poses_3d" -ge 1200 ] && echo ok || echo FAIL)" "3D mode, $poses_3d of $SCANS_3D scans have a pose (at least 1200)"
report "$([ "$poses_2d" -ge 4662 ] && echo ok || echo FAIL)" "2D mode, $poses_2d of $SCANS_2D scans have a pose (at least 95 %)"
report "$times" "normalized point times of the 3D clouds are right"
echo "[demo] RESULT: $result (only these three checks; the accuracy criterion of the replication is not part of this demo and was not met)"
[ "$result" = PASS ]
