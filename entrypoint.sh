#!/bin/bash
# MBOT_ID=101 (the sim's fleet id: namespace mbot_101), MBOT_EXPLORE=true|false, MBOT_LASER_RANGE=<m> (empty: 3 m, theirs),
#   MBOT_MAP_RESOLUTION=<m> (empty: 0.01, theirs), MBOT_EXPLORER=bruteforce|wavefront
#   MBOT_START_TIMEOUT=600 (s), MBOT_START_TRIES=5
#
# nav2's lifecycle manager brings its servers up once: when a request of that bringup is lost (many robots starting
# together, a loaded host) it reports "Aborting bringup" and the stack stays up without navigation for good; a lost
# answer to launch leaves it waiting silently. So the stack is watched until nav2 reports its nodes active: on
# "Aborting bringup", or after MBOT_START_TIMEOUT without either, it is started again, MBOT_START_TRIES times; then
# the container exits 1. The timeout is long on purpose: with ROS 2's default discovery two dozen robots on a host
# take minutes to find their own nodes, and starting a slow stack again only adds to that traffic (measured: 120 s
# kept 24 robots restarting for ten minutes). With a discovery server a start takes seconds: 120 is plenty there.
source /opt/ros/jazzy/setup.bash
source /opt/mbot_ws/install/setup.bash
TIMEOUT=${MBOT_START_TIMEOUT:-600}; TRIES=${MBOT_START_TRIES:-5}; S=/tmp/mbot_stack_state; pid=
stop() {   # SIGTERM: launch shuts its nodes down on it (a script's background job ignores SIGINT); then whatever is left
  [ -n "$pid" ] || return 0
  kill -TERM "$pid" 2>/dev/null
  for _ in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
  kill -KILL "$pid" 2>/dev/null; wait "$pid" 2>/dev/null; pid=
  pkill -KILL -P $$ 2>/dev/null; sleep 1   # nodes that outlived launch are this script's children now
}
trap 'stop; exit 0' TERM INT
# an empty laser_range:= or map_resolution:= is a malformed launch argument: passed only when set
args=(namespace:=mbot_${MBOT_ID:-101} explore:=${MBOT_EXPLORE:-true} explorer:=${MBOT_EXPLORER:-bruteforce})
[ -n "${MBOT_LASER_RANGE:-}" ] && args+=(laser_range:=$MBOT_LASER_RANGE)
[ -n "${MBOT_MAP_RESOLUTION:-}" ] && args+=(map_resolution:=$MBOT_MAP_RESOLUTION)
for try in $(seq 1 "$TRIES"); do
  rm -f $S.up $S.failed
  ros2 launch /opt/mbot_stack/mbot_stack.launch.py "${args[@]}" "$@" \
    > >(while IFS= read -r line; do   # a bash loop: mawk reads a pipe in blocks, the lines would arrive minutes late
          printf '%s\n' "$line"
          case "$line" in *"Managed nodes are active"*) touch $S.up ;; *"Aborting bringup"*) touch $S.failed ;; esac
        done) 2>&1 &
  pid=$!; t0=$SECONDS
  until [ -f $S.up ] || [ -f $S.failed ] || [ $((SECONDS - t0)) -ge "$TIMEOUT" ] || ! kill -0 $pid 2>/dev/null; do sleep 1; done
  if [ -f $S.up ]; then
    echo "[mbot_stack] mbot_${MBOT_ID:-101}: nav2 active after $((SECONDS - t0)) s (start $try)"
    wait $pid; exit $?
  fi
  echo "[mbot_stack] mbot_${MBOT_ID:-101}: nav2 not active after $((SECONDS - t0)) s (start $try of $TRIES): starting again"
  stop; sleep $((RANDOM % 5))
done
echo "[mbot_stack] mbot_${MBOT_ID:-101}: nav2 did not come up in $TRIES starts"; exit 1
