#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /karaburan/ros_ws/install/setup.bash
mkdir -p /results

xvfb-run -a -s '-screen 0 1280x720x24' bash -c '
  glxinfo -B > /tmp/karaburan-renderer.log
  cat /tmp/karaburan-renderer.log
  status=0
  bash /karaburan/ros_ws/install/karaburan_navigation_tests/share/karaburan_navigation_tests/scripts/run_simulation_tests.sh /results || status=$?
  for report in /results/test-results-*; do
    [[ -d "$report" ]] && cp /tmp/karaburan-renderer.log "$report/renderer.log"
  done
  exit "$status"
'
