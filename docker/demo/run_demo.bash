#!/usr/bin/env bash
# Headless Swarm-Formation demo: seven drones fly a regular hexagon formation
# through a random forest (the repository's normal_hexagon.launch scenario),
# evaluated with the paper's Table I metrics by formation_monitor.py.
#
# Environment:
#   DEMO_DENSITIES  space-separated name:obs_num:circle_num (default "default:60:20",
#                   the repository's map; e.g. "sparse:30:10 medium:60:20 dense:90:30")
#   DEMO_SEEDS      map seeds (default "1")
#   DEMO_MAX_VEL    velocity limit in m/s (default 1.5 as in the repo; paper Table I: 0.5)
#   DEMO_TIMEOUT    seconds of flight per trial before giving up (default 240)
#   DEMO_OUT_DIR    where per-trial JSON and launch logs go (default: a temp dir)
set -u
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "${WS_DIR:-/ws}/devel/setup.bash"

DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DENSITIES="${DEMO_DENSITIES:-default:60:20}"
SEEDS="${DEMO_SEEDS:-1}"
MAX_VEL="${DEMO_MAX_VEL:-1.5}"
TIMEOUT="${DEMO_TIMEOUT:-240}"
DEMO_OUT_DIR="${DEMO_OUT_DIR:-$(mktemp -d -t swarm_formation_XXXXXX)}"
export DEMO_OUT_DIR ROS_HOME="${DEMO_OUT_DIR}/ros"
mkdir -p "${ROS_HOME}"
echo "[demo] output dir: ${DEMO_OUT_DIR}; max_vel=${MAX_VEL} m/s"

for dens in ${DENSITIES}; do
  IFS=: read -r name obs circ <<< "${dens}"
  for seed in ${SEEDS}; do
    label="${name}_seed${seed}"
    echo "[demo] === trial ${label}: ${obs} cylinders + ${circ} rings ==="
    roslaunch "${DEMO_DIR}/demo_hexagon.launch" seed:="${seed}" \
      obs_num:="${obs}" circle_num:="${circ}" max_vel:="${MAX_VEL}" \
      > "${DEMO_OUT_DIR}/${label}_launch.log" 2>&1 &
    launch_pid=$!
    roscore_wait=0
    until rostopic list > /dev/null 2>&1 || [ "${roscore_wait}" -ge 60 ]; do
      sleep 1; roscore_wait=$((roscore_wait + 1))
    done
    python3 "${DEMO_DIR}/formation_monitor.py" _label:="${label}" _timeout:="${TIMEOUT}" \
      2>&1 | grep --line-buffered '\[demo\]'
    kill -INT "${launch_pid}" 2> /dev/null
    wait "${launch_pid}" 2> /dev/null
    grep -c "too close" "${DEMO_OUT_DIR}/${label}_launch.log" \
      | sed "s/^/[demo] planner 'too close' warnings in ${label}: /"
  done
done

python3 - "${DEMO_OUT_DIR}" << 'EOF'
import glob
import json
import sys

rows = [json.load(open(f)) for f in sorted(glob.glob(sys.argv[1] + '/*.json'))]
groups = {}
for r in rows:
    groups.setdefault(r['label'].rsplit('_seed', 1)[0], []).append(r)
print('[demo] SUMMARY (paper Table I, ours: sparse 100% / 0.77 m / 0.0032, '
      'medium 100% / 0.90 m / 0.0045, dense 95% / 1.25 m / 0.0107)')
ok_all = bool(rows)
for name, rs in groups.items():
    succ = [r for r in rs if r['success']]
    ok_all = ok_all and bool(succ)
    es = sum(r['e_sim_mean'] for r in succ) / max(len(succ), 1)
    ed = sum(r['e_dist_mean'] for r in succ) / max(len(succ), 1)
    print('[demo] %-8s success %d/%d (%.0f%%)  e_dist %.3f m  e_sim %.4f' % (
        name, len(succ), len(rs), 100.0 * len(succ) / len(rs), ed, es))
print('[demo] RESULT: %s' % ('PASS' if ok_all else 'FAIL'))
EOF
