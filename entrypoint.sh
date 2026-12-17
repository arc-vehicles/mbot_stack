#!/bin/bash
# MBOT_ID=101 (the sim's fleet id: namespace mbot_101), MBOT_EXPLORE=true|false, MBOT_LASER_RANGE=<m> (empty: 3 m, theirs),
#   MBOT_MAP_RESOLUTION=<m> (empty: 0.01, theirs), MBOT_EXPLORER=bruteforce|wavefront
#   MBOT_START_TIMEOUT=600 (s), MBOT_START_TRIES=5
#
# nav2's lifecycle manager brings its servers up once: when a request of that bringup is lost (many robots starting
# together, a loaded host) it reports "Aborting bringup" and the stack stays up without navigation for good; a lost
# answer to launch leaves it waiting silently. So the stack is watched until nav2 reports its nodes active: on
# "Aborting bringup", or after MBOT_START_TIMEOUT without either, it is started again, MBOT_START_TRIES times; then
# the container exits 1. A stack of which a process crashes later is started again too. The timeout is long on purpose: with ROS 2's default discovery two dozen robots on a host
# take minutes to find their own nodes, and starting a slow stack again only adds to that traffic (measured: 120 s
# kept 24 robots restarting for ten minutes). With a discovery server a start takes seconds: 120 is plenty there.
#
# MBOT_IDS=101-160 (or 101,103,110-119): all those robots' stacks in this one container, MBOT_STAGGER (1) s apart, each robot's
#   output in /logs/mbot_<id>.log; the container prints the starts, the elevator rides and, every minute, how many are up.
#   With ROS_DISCOVERY_SERVER=<this host's own address>:<port> the container runs the Fast DDS discovery servers of its robots
#   itself, one for every MBOT_PER_DISCOVERY (12) robots: a server that a hundred participants join at once falls behind for
#   good. The k-th has port + k and the server id <the address's last number> + k; the simulator is told all of them (README).
if [ -n "${MBOT_IDS:-}" ]; then
  source /opt/ros/jazzy/setup.bash
  own=; per=${MBOT_PER_DISCOVERY:-12}
  if [[ "${ROS_DISCOVERY_SERVER:-}" =~ ^([0-9.]+):([0-9]+)$ ]]; then
    ip=${BASH_REMATCH[1]}; port=${BASH_REMATCH[2]}; n=${ip##*.}
    [[ " $(hostname -I) 127.0.0.1 " == *" $ip "* ]] && own=1
  fi
  mkdir -p /logs; ids=(); pids=(); for part in ${MBOT_IDS//,/ }; do ids+=($(seq "${part%-*}" "${part#*-}")); done; unset MBOT_IDS
  trap 'kill -TERM $(jobs -p) 2>/dev/null; wait; exit 0' TERM INT
  for i in "${!ids[@]}"; do
    id=${ids[$i]}
    if [ -n "$own" ] && [ $((i % per)) -eq 0 ]; then
      k=$((i / per)); fastdds discovery -i $((n + k)) -l "$ip" -p $((port + k)) > "/tmp/discovery_$k.log" 2>&1 &
      echo "[fleet] discovery server $((n + k)) at $ip:$((port + k))"; sleep 2
      export ROS_DISCOVERY_SERVER="$(printf ';%.0s' $(seq 1 $((n + k))))$ip:$((port + k))"   # a server's place in the list is its id
    fi
    MBOT_ID=$id /entrypoint.sh "$@" > >(tee "/logs/mbot_$id.log" | grep --line-buffered -E '^\[mbot_stack\]|\[ride\]') 2>&1 &
    pids+=($!); sleep "${MBOT_STAGGER:-1}"
  done
  echo "[fleet] ${#ids[@]} stacks started (${ids[0]}..${ids[-1]})"
  while ps -o pid= -p "$(IFS=,; echo "${pids[*]}")" > /dev/null; do   # until every stack has ended
    sleep 60 & wait $!
    echo "[fleet] up $(grep -l 'nav2 active after' /logs/mbot_*.log 2>/dev/null | wc -l) of ${#ids[@]}, goals reached $(cat /logs/mbot_*.log | grep -c 'Goal succeeded'), rides $(cat /logs/mbot_*.log | grep -c 'out on floor')"
  done
  kill $(jobs -p) 2>/dev/null
  exit 0
fi
source /opt/ros/jazzy/setup.bash
source /opt/mbot_ws/install/setup.bash
TIMEOUT=${MBOT_START_TIMEOUT:-600}; TRIES=${MBOT_START_TRIES:-5}; S=/tmp/mbot_stack_state_${MBOT_ID:-101}; pid=
stop() {   # SIGTERM: launch shuts its nodes down on it (a script's background job ignores SIGINT); then whatever is left
  [ -n "$pid" ] || return 0
  kill -TERM "$pid" 2>/dev/null
  for _ in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
  kill -KILL -- "-$pid" 2>/dev/null; wait "$pid" 2>/dev/null; pid=; sleep 1   # its whole session: nodes that outlived it too
}
trap 'stop; exit 0' TERM INT
# an empty laser_range:= or map_resolution:= is a malformed launch argument: passed only when set
args=(namespace:=mbot_${MBOT_ID:-101} explore:=${MBOT_EXPLORE:-true} explorer:=${MBOT_EXPLORER:-bruteforce})
[ -n "${MBOT_LASER_RANGE:-}" ] && args+=(laser_range:=$MBOT_LASER_RANGE)
[ -n "${MBOT_MAP_RESOLUTION:-}" ] && args+=(map_resolution:=$MBOT_MAP_RESOLUTION)
try=0
while [ $((++try)) -le "$TRIES" ]; do
  rm -f $S.up $S.failed $S.died
  setsid ros2 launch /opt/mbot_stack/mbot_stack.launch.py "${args[@]}" "$@" \
    > >(while IFS= read -r line; do   # a bash loop: mawk reads a pipe in blocks, the lines would arrive minutes late
          printf '%s\n' "$line"
          case "$line" in *"Managed nodes are active"*) touch $S.up ;; *"Aborting bringup"*) touch $S.failed ;; *"process has died"*) touch $S.died ;; esac
        done) 2>&1 &
  pid=$!; t0=$SECONDS
  until [ -f $S.up ] || [ -f $S.failed ] || [ $((SECONDS - t0)) -ge "$TIMEOUT" ] || ! kill -0 $pid 2>/dev/null; do sleep 1; done
  if [ -f $S.up ]; then
    echo "[mbot_stack] mbot_${MBOT_ID:-101}: nav2 active after $((SECONDS - t0)) s (start $try)"
    while kill -0 $pid 2>/dev/null && [ ! -f $S.died ]; do sleep 2; done
    [ -f $S.died ] || { wait $pid; exit $?; }
    # one of its processes crashed (seen: nav2's, exit code -11): launch carries on without it and the robot stands for good
    echo "[mbot_stack] mbot_${MBOT_ID:-101}: a process of the stack died: starting again"
    stop; try=0; continue
  fi
  echo "[mbot_stack] mbot_${MBOT_ID:-101}: nav2 not active after $((SECONDS - t0)) s (start $try of $TRIES): starting again"
  stop; sleep $((RANDOM % 5))
done
echo "[mbot_stack] mbot_${MBOT_ID:-101}: nav2 did not come up in $TRIES starts"; exit 1
