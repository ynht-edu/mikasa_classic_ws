#!/usr/bin/env bash
# fly.sh <run_dir> [demo.launch.xml args...]: one headless run (use_viz:=true for rviz), stops when the judge writes result.yaml
set -u
run_dir=$(realpath -m "$1")
shift
mkdir -p "$run_dir"
rm -f "$run_dir/result.yaml"

# a background job ignores SIGINT, launch and its nodes need it to shut down
setsid env --default-signal=INT ros2 launch mikasa_bringup demo.launch.xml headless:=true use_viz:=false \
  sitl_dir:="$run_dir/sitl" eval_dir:="$run_dir" "$@" > "$run_dir/launch.log" 2>&1 &
launch=$!
# leftovers of this launch would talk to the next run
trap 'kill -INT $launch 2>/dev/null; wait $launch; kill -KILL -- -$launch 2>/dev/null' EXIT

for _ in $(seq "${FLY_TIMEOUT:-300}"); do
  [ -s "$run_dir/result.yaml" ] && break
  kill -0 $launch 2>/dev/null || break
  sleep 1
done
sleep 1
cat "$run_dir/result.yaml" 2>/dev/null || { echo "no result, see $run_dir/launch.log"; exit 1; }
