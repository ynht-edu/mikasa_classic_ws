#!/usr/bin/env bash
# run_sitl.sh <work_dir> <ardupilot_dir> <param_file> [args...]: one work dir per drone, so eeprom.bin and logs are not shared
set -e
work_dir=$1
ardupilot_dir=$(realpath -m "$2")
param_file=$(realpath -m "$3")
shift 3

arducopter=$ardupilot_dir/build/sitl/bin/arducopter
defaults=$ardupilot_dir/Tools/autotest/default_params
if [ ! -x "$arducopter" ]; then
  echo "no SITL at $arducopter, build ArduPilot and set ARDUPILOT_HOME" >&2
  exit 1
fi

mkdir -p "$work_dir"
cd "$work_dir"
exec "$arducopter" "$@" --defaults "$defaults/copter.parm,$defaults/gazebo-iris.parm,$param_file"
