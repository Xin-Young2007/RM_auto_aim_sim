#!/usr/bin/env bash
# End-to-end ROS2 checks for the Power Rune module.
# Usage: tests/run_ros_case.sh <big|small|strict|disabled>
# Starts one rm_auto_aim_sim on an isolated ROS_DOMAIN_ID (default 93, override with
# ROS_DOMAIN_ID=...), runs tests/ros_rune_check.py, stops the sim, exits with its status.
# big      -> config/sim.yaml (rune ON, big, auto start, forgiving default) ~17 s
# small    -> generated fixture (small, cw, auto_start=false, seed 7,
#             forgiving default: duplicate/wrong hits ignored)             ~22 s
# strict   -> generated fixture (small, cw, auto_start=false, seed 7,
#             rune_wrong_hit_fails=true: wrong/duplicate hit fails)        ~16 s
# disabled -> generated fixture (rune_enabled=false)                       ~8 s
# Evidence JSON: ${EVIDENCE_DIR:-/tmp}/ros_evidence_<mode>.json
set +u
set -o pipefail
mode=${1:-big}
REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
TESTS="$REPO/src/rm_auto_aim_sim/tests"
CONFIG="$REPO/src/rm_auto_aim_sim/config/sim.yaml"
export CONDA_PREFIX="${CONDA_PREFIX:-/home/twy/mujoco_env}"
source /opt/ros/humble/setup.bash
export DISPLAY="${DISPLAY:-:1}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-93}"
export MUJOCO_GL="${MUJOCO_GL:-egl}" __NV_PRIME_RENDER_OFFLOAD="${__NV_PRIME_RENDER_OFFLOAD:-1}" \
       __GLX_VENDOR_LIBRARY_NAME="${__GLX_VENDOR_LIBRARY_NAME:-nvidia}" \
       __EGL_VENDOR_LIBRARY_FILENAMES="${__EGL_VENDOR_LIBRARY_FILENAMES:-/usr/share/glvnd/egl_vendor.d/10_nvidia.json}"
work="${EVIDENCE_DIR:-/tmp}"
mkdir -p "$work"
case "$mode" in
  big) duration=17 ;;
  small|strict)
    if [ "$mode" = "small" ]; then duration=22; strict=false; else duration=16; strict=true; fi
    cfg="$work/ros_${mode}.yaml"
    /usr/bin/python3 - "$CONFIG" "$cfg" "$strict" <<'PY'
import sys
from pathlib import Path
src, out = Path(sys.argv[1]).read_text(), Path(sys.argv[2])
over = {"scene_path": '"%s/src/rm_auto_aim_sim/scenes/lab.xml"' % str(Path(sys.argv[1]).resolve().parents[3]),
        "camera_enabled": "false", "rune_mode": '"small"', "rune_direction": '"cw"',
        "rune_auto_start": "false", "rune_initial_angle": "0.0", "rune_seed": "7",
        "rune_wrong_hit_fails": sys.argv[3]}
lines = []
for line in src.splitlines():
    s = line.lstrip()
    for k, v in over.items():
        if s.startswith(k + ":"):
            line = line[:len(line) - len(s)] + f"{k}: {v}"
    lines.append(line)
out.write_text("\n".join(lines) + "\n")
PY
    CONFIG="$cfg" ;;
  disabled)
    duration=9
    cfg="$work/ros_disabled.yaml"
    /usr/bin/python3 - "$CONFIG" "$cfg" <<'PY'
import sys
from pathlib import Path
src, out = Path(sys.argv[1]).read_text(), Path(sys.argv[2])
over = {"scene_path": '"%s/src/rm_auto_aim_sim/scenes/lab.xml"' % str(Path(sys.argv[1]).resolve().parents[3]),
        "camera_enabled": "false", "rune_enabled": "false"}
lines = []
for line in src.splitlines():
    s = line.lstrip()
    for k, v in over.items():
        if s.startswith(k + ":"):
            line = line[:len(line) - len(s)] + f"{k}: {v}"
    lines.append(line)
out.write_text("\n".join(lines) + "\n")
PY
    CONFIG="$cfg" ;;
  *) echo "unknown mode $mode" >&2; exit 2 ;;
esac
sim_log="$work/ros_${mode}_sim.log"
"$REPO/build/rm_auto_aim_sim/rm_auto_aim_sim" --config "$CONFIG" --duration "$duration" > "$sim_log" 2>&1 &
sim_pid=$!
sleep 2.5
if ! kill -0 "$sim_pid" 2>/dev/null; then echo "SIM FAILED TO START"; tail -5 "$sim_log"; exit 2; fi
timeout 45 /usr/bin/python3 "$TESTS/ros_rune_check.py" "$mode" --evidence-dir "$work"
harness_rc=$?
wait "$sim_pid" 2>/dev/null
sim_rc=$?
echo "sim_rc=$sim_rc harness_rc=$harness_rc (sim log: $sim_log)"
exit $harness_rc
