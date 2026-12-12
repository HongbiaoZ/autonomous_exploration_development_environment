#!/bin/bash
# Headless demo of the CMU autonomous exploration development environment.
# MODE=tare (default): TARE exploration planner explores WORLD until it reports completion.
# MODE=waypoint: waypoint_example follows the bundled garage waypoints (WORLD=garage only).
set -u
MODE=${MODE:-tare}; WORLD=${WORLD:-garage}; TIMEOUT=${TIMEOUT:-2400}
DOM=${ROS_DOMAIN_ID:-0}
export ROS_MASTER_URI=http://localhost:$((11300 + DOM))
export GAZEBO_MASTER_URI=http://localhost:$((11345 + DOM))
export MODE TIMEOUT
mkdir -p /tmp/demo; rm -f /tmp/demo/status /tmp/demo/stop
source /ws/devel/setup.bash
export ROS_LOG_DIR=/tmp/demo/roslog
echo "[demo] mode=$MODE world=$WORLD timeout=${TIMEOUT}s ROS_MASTER_URI=$ROS_MASTER_URI GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI"
[ "$MODE" = waypoint ] && [ "$WORLD" != garage ] && { echo "[demo] waypoint mode has waypoints for garage only"; exit 2; }

roscore -p $((11300 + DOM)) > /tmp/demo/roscore.log 2>&1 &
for i in $(seq 60); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
CONN=true; [ "$WORLD" = indoor ] && CONN=false
[ "$WORLD" = tunnel ] || [ "$WORLD" = campus ] || [ "$WORLD" = forest ] && CONN=false
roslaunch --wait /ws/docker/system_headless.launch world_name:=$WORLD checkTerrainConn:=$CONN > /tmp/demo/system.log 2>&1 &
for i in $(seq 180); do
  rostopic echo -n 1 /registered_scan/header/seq >/dev/null 2>&1 && break; sleep 1
done
rostopic echo -n 1 /registered_scan/header/seq >/dev/null 2>&1 || { echo "[demo] no lidar scan; tail of system.log:"; tail -30 /tmp/demo/system.log; echo "[demo] RESULT: FAIL"; exit 1; }
echo "[demo] simulation stack up (gzserver, vehicleSimulator, localPlanner, terrainAnalysis, visualizationTools)"

export WAYPOINTS=$(rospack find waypoint_example)/data/waypoints_garage.ply
python3 /ws/docker/metrics.py &
MPID=$!
if [ "$MODE" = tare ]; then
  roslaunch tare_planner explore_$WORLD.launch rviz:=false > /tmp/demo/planner.log 2>&1 &
else
  roslaunch waypoint_example waypoint_example_garage.launch > /tmp/demo/planner.log 2>&1 &
fi
PPID2=$!
START=$(date +%s)
while kill -0 $MPID 2>/dev/null; do
  if ! kill -0 $PPID2 2>/dev/null; then echo "[demo] planner launch exited"; touch /tmp/demo/stop; fi
  sleep 5
done
WALL=$(( $(date +%s) - START ))
grep -E "Exploration completed|Return home completed" /tmp/demo/planner.log | head -2 | sed 's/^/[tare] /'
STATUS=$(cat /tmp/demo/status 2>/dev/null || echo unknown)
echo "[demo] wall time ${WALL}s, status: $STATUS, host load: $(cut -d' ' -f1-3 /proc/loadavg)"
pkill -INT -f roslaunch; sleep 5; pkill -9 -f gzserver; pkill -f roscore
if [ "$MODE" = tare ] && [ "$STATUS" = finished ]; then echo "[demo] RESULT: PASS (TARE explored $WORLD and reported completion)"
elif [ "$MODE" = waypoint ] && [ "$STATUS" = finished ]; then echo "[demo] RESULT: PASS (waypoint following on garage finished)"
elif [ "$STATUS" = timeout ]; then echo "[demo] RESULT: PARTIAL (timeout at ${TIMEOUT}s sim before completion)"
else echo "[demo] RESULT: FAIL"; fi
