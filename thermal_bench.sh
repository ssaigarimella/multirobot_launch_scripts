#!/bin/bash
# thermal_bench.sh - bench study of the onboard computer under each perception
# configuration (paper table "Steady-state onboard computer behavior").
#
#   ./thermal_bench.sh setup  delta ghost thunderstrike      copy tools, start the two loggers
#   ./thermal_bench.sh run    delta ghost thunderstrike -- full:360 map_only:720 idle:720 both:720 vo_only:720
#   ./thermal_bench.sh watch  buckshee -- full:360            label only: never touches the stack
#   ./thermal_bench.sh finish delta ghost thunderstrike [dir] stop loggers, pull CSVs to reports/thermal/<dir>
#   ./thermal_bench.sh status delta ...
#   ./thermal_bench.sh mapper_stats delta <label> [nokill]   keep the mapper's own rate statistics (ends the mapper)
#
# A phase is name:seconds. The drones run the same list side by side.
#   full      the stack exactly as it is running now (all eight tabs)
#   idle      stack stopped, container up, nothing launched
#   both      tab 1 only: camera + visual odometry + mapper, two containers (as flown)
#   vo_only   tab 1 with the mapper's container ended (run right after `both`)
#   map_only  camera + mapper with a fixed pose, no visual odometry
# Rows between phases are labelled `transition` and are not analysed.
# A phase with the mapper ends by stopping the mapper cleanly (SIGINT), which
# is the only way to get its own rate statistics; `full` therefore leaves the
# stack without its mapper.
#
# The loggers only READ (sysfs on the host, three small topics in the
# container). The phases stop and start the stack with the usual tools
# (fleet_ctl stop, launch_fleet_tmux.sh --tab). The power mode is not changed
# here. The stack is left STOPPED after `run`; bring it up again as usual.
#
# On the drone:  experiment_logs/thermal/thermal_<drone>_<stamp>.csv  (thermal_sampler.py)
#                experiment_logs/thermal/rates_<drone>_<stamp>.csv    (thermal_rates.py)

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/credentials.env" 2>/dev/null
: "${JETSON_PASS:?credentials.env missing - copy credentials.env.example and fill it in}"

WS=/mnt/nova_ssd/workspaces/isaac_ros-dev
CWS=/workspaces/isaac_ros-dev
TDIR="$WS/experiment_logs/thermal"
CTDIR="$CWS/experiment_logs/thermal"
CONTAINER=isaac_ros_realsense
STEADY_S=240                      # the analysis uses the last STEADY_S of a phase

declare -A IPS=( [delta]=192.168.0.40 [buckshee]=192.168.0.60 [ghost]=192.168.0.50 [thunderstrike]=192.168.0.70 )
declare -A IDS=( [delta]=1 [buckshee]=2 [ghost]=3 [thunderstrike]=4 )
for d in "${!IPS[@]}"; do v="FLEET_IP_$d"; [ -n "${!v:-}" ] && IPS[$d]="${!v}"; done

ssh_d(){ local d="$1"; shift
  sshpass -p "$JETSON_PASS" ssh -o StrictHostKeyChecking=no -o LogLevel=ERROR \
    -o ConnectTimeout=8 "$d@${IPS[$d]}" "$@"; }
say(){ echo "$(date +%H:%M:%S) $*"; }
setphase(){ ssh_d "$1" "echo $2 > $TDIR/phase"; }

# mean rate [Hz] of one column of the newest rates CSV over its last $3 rows
rate(){ local d="$1" col="$2" n="${3:-6}"
  ssh_d "$d" "F=\$(ls -t $TDIR/rates_${d}_*.csv 2>/dev/null | head -1); [ -n \"\$F\" ] && tail -n $n \"\$F\" | awk -F, -v c=$col 'NR>0 && \$2>0 {s+=\$c; t+=\$2} END{ if (t>0) printf \"%.1f\", s/t; else printf \"0.0\" }'"; }
# wait until column $2 is alive (rate above $3 Hz); give up after $4 s
wait_rate(){ local d="$1" col="$2" min="$3" to="$4" t=0 r
  while [ "$t" -lt "$to" ]; do
    sleep 5; t=$((t+5)); r=$(rate "$d" "$col" 5)
    awk -v r="${r:-0}" -v m="$min" 'BEGIN{exit !(r>m)}' && return 0
  done; return 1; }

# Mirror re-enumerated USB device nodes into the container for 45 s after a
# launch that starts the camera. The camera driver resets the camera at launch
# on some vehicles (thunderstrike); it comes back under a new /dev/bus/usb node
# that the container cannot see, and librealsense then retries "failed to set
# power state" for ever. Same step as the fleet console's bring-up.
devsync(){ local d="$1"
  ssh_d "$d" "cat > /tmp/devsync.sh" < "$HERE/tools/devsync.sh"
  ssh_d "$d" "sh /tmp/devsync.sh 45" >/dev/null 2>&1 & }

# The mapper prints its own rate and delay statistics (depth frames integrated
# per second, distance-field updates per second) only when it exits cleanly.
# End it with SIGINT and keep the block: experiment_logs/thermal/mapper_<drone>_stats.txt
#   mapper_stats <drone> <label> [nokill]     nokill = the mapper has already exited
mapper_stats(){ local d="$1" label="$2" nokill="${3:-}"
  [ -n "$nokill" ] || ssh_d "$d" "docker exec $CONTAINER pkill -INT -f '__node:=nvblox_containe[r]'; sleep 7"
  ssh_d "$d" "F=\$(ls -t $WS/experiment_logs/pane_fleet_tab1_*.log $TDIR/pane_maponly_*.log 2>/dev/null | head -1)
    { echo \"### \$(date +%s) $label pmode=\$(cat /var/lib/nvpmodel/status) \$F\"
      grep -a -A9 'NVBlox Rates' \"\$F\" | tail -10
      grep -a -A9 'NVBlox Delays' \"\$F\" | tail -10; } >> $TDIR/mapper_${d}_stats.txt; true"; }

cmd_setup(){
  local stamp; stamp=$(date -u +%Y%m%d_%H%M%S)
  for d in "$@"; do
    [ -n "${IPS[$d]:-}" ] || { echo "  $d: unknown drone"; continue; }
    ssh_d "$d" "mkdir -p $TDIR && chmod 777 $TDIR && echo transition > $TDIR/phase" || { echo "  $d: unreachable"; continue; }
    for f in thermal_sampler.py thermal_rates.py thermal_maponly.launch.py; do
      ssh_d "$d" "cat > $TDIR/$f" < "$HERE/tools/$f"
    done
    ssh_d "$d" "cat > $TDIR/udp.xml" <<'EOS'
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type></transport_descriptor>
  </transport_descriptors>
  <participant profile_name="udp_only" is_default_profile="true">
    <rtps><userTransports><transport_id>udp</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports></rtps>
  </participant>
</profiles>
EOS
    ssh_d "$d" "cat > $TDIR/run_rates.sh" <<EOS
#!/bin/bash
docker exec -u admin $CONTAINER bash -c "source /opt/ros/humble/setup.bash && source $CWS/install/setup.bash && export ROS_DOMAIN_ID=${IDS[$d]} ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE=$CTDIR/udp.xml && exec python3 -u $CTDIR/thermal_rates.py $CTDIR/rates_${d}_${stamp}.csv"
EOS
    ssh_d "$d" "cat > $TDIR/run_maponly.sh" <<EOS
#!/bin/bash
docker exec -it -u admin $CONTAINER bash -c "source /opt/ros/humble/setup.bash && source $CWS/install/setup.bash && export ROS_DOMAIN_ID=${IDS[$d]} ROS_LOCALHOST_ONLY=0 && ros2 launch $CTDIR/thermal_maponly.launch.py"
EOS
    ssh_d "$d" "
      tmux kill-session -t thermal_log 2>/dev/null; tmux kill-session -t thermal_rates 2>/dev/null
      docker exec $CONTAINER pkill -INT -f '[t]hermal_rates.py' 2>/dev/null
      tmux new-session -d -s thermal_log \"python3 -u $TDIR/thermal_sampler.py $TDIR/thermal_${d}_${stamp}.csv $TDIR/phase\"
      tmux new-session -d -s thermal_rates \"bash $TDIR/run_rates.sh\"
      sleep 2; tmux has-session -t thermal_log 2>/dev/null && tmux has-session -t thermal_rates 2>/dev/null \
        && echo '  $d: loggers started ($stamp)' || echo '  $d: LOGGER START FAILED'"
  done
}

run_one(){
  local d="$1"; shift
  local spec ph dur ok
  for spec in "$@"; do
    ph="${spec%%:*}"; dur="${spec##*:}"; ok=1
    setphase "$d" transition
    case "$ph" in
      full) ;;
      idle)
        "$HERE/fleet_ctl" stop "$d" >/dev/null 2>&1 ;;
      both)
        "$HERE/fleet_ctl" stop "$d" >/dev/null 2>&1; sleep 3
        TAB_DETACHED=1 "$HERE/launch_fleet_tmux.sh" --tab "$d" 1 >/dev/null 2>&1
        devsync "$d"
        wait_rate "$d" 3 5 150 && wait_rate "$d" 5 0.5 120 || ok=0 ;;
      vo_only)
        ssh_d "$d" "docker exec $CONTAINER pkill -INT -f '__node:=nvblox_containe[r]'; sleep 8; docker exec $CONTAINER pkill -9 -f '__node:=nvblox_containe[r]'; true"
        sleep 10
        awk -v r="$(rate "$d" 5 5)" 'BEGIN{exit !(r<0.2)}' && wait_rate "$d" 3 5 30 || ok=0 ;;
      map_only)
        "$HERE/fleet_ctl" stop "$d" >/dev/null 2>&1; sleep 3
        ssh_d "$d" "tmux new-session -d -x 220 -y 50 -s fleet_thermal \"bash $TDIR/run_maponly.sh; exec bash\"; tmux pipe-pane -o -t fleet_thermal \"cat >> $TDIR/pane_maponly_\$(date +%s).log\""
        devsync "$d"
        wait_rate "$d" 5 0.5 150 && wait_rate "$d" 4 20 90 || ok=0 ;;
      *) say "$d: unknown phase $ph"; continue ;;
    esac
    if [ "$ok" = 0 ]; then
      say "$d: $ph DID NOT COME UP (vo $(rate "$d" 3) Hz, mapper $(rate "$d" 5) Hz) - skipped"
      setphase "$d" "${ph}_failed"; continue
    fi
    setphase "$d" "$ph"
    say "$d: $ph for ${dur}s  (vo $(rate "$d" 3) Hz, depth $(rate "$d" 4) Hz, mapper $(rate "$d" 5) Hz)"
    sleep "$dur"
    setphase "$d" transition
    case "$ph" in
      both|map_only) mapper_stats "$d" "$ph" ;;
      full) [ "${WATCH_ONLY:-0}" = 1 ] || mapper_stats "$d" "$ph" ;;
    esac
    say "$d: $ph done   $(ssh_d "$d" "tail -1 \$(ls -t $TDIR/thermal_${d}_*.csv | head -1) | awk -F, '{printf \"tj %.1f C, in %.1f W, thr %s/%s/%s\", \$4, \$27/1000, \$15, \$16, \$17}'")"
  done
  setphase "$d" transition
}

cmd_run(){
  local drones=() phases=() seen=0
  for a in "$@"; do
    if [ "$a" = "--" ]; then seen=1; elif [ "$seen" = 0 ]; then drones+=("$a"); else phases+=("$a"); fi
  done
  [ ${#phases[@]} -gt 0 ] || { echo "no phases given"; exit 2; }
  say "phases: ${phases[*]}   drones: ${drones[*]}"
  for d in "${drones[@]}"; do run_one "$d" "${phases[@]}" & done
  wait
  if [ "${WATCH_ONLY:-0}" != 1 ]; then
    for d in "${drones[@]}"; do "$HERE/fleet_ctl" stop "$d" >/dev/null 2>&1; done
    say "run finished; the stack is STOPPED on: ${drones[*]}"
  fi
}

cmd_finish(){
  local drones=() dir=""
  for a in "$@"; do [ -n "${IPS[$a]:-}" ] && drones+=("$a") || dir="$a"; done
  dir="$HERE/reports/thermal/${dir:-bench_$(date +%Y-%m-%d)}"
  for d in "${drones[@]}"; do
    ssh_d "$d" "tmux kill-session -t thermal_log 2>/dev/null; docker exec $CONTAINER pkill -INT -f '[t]hermal_rates.py' 2>/dev/null; sleep 1; tmux kill-session -t thermal_rates 2>/dev/null; true"
    mkdir -p "$dir/$d"
    sshpass -p "$JETSON_PASS" scp -q -o StrictHostKeyChecking=no -o LogLevel=ERROR \
      "$d@${IPS[$d]}:$TDIR/*_${d}_*" "$dir/$d/" && echo "  $d: $(ls "$dir/$d" | wc -l) files -> $dir/$d"
  done
}

cmd_status(){
  for d in "$@"; do
    ssh_d "$d" "printf '%-14s phase=%-12s ' $d \"\$(cat $TDIR/phase 2>/dev/null)\"; tail -1 \$(ls -t $TDIR/thermal_${d}_*.csv 2>/dev/null | head -1) 2>/dev/null | awk -F, '{printf \"tj %.1f C  in %.1f W  thr %s/%s/%s  \", \$4, \$27/1000, \$15, \$16, \$17}'"
    echo "vo $(rate "$d" 3) Hz  depth $(rate "$d" 4) Hz  mapper $(rate "$d" 5) Hz"
  done
}

CMD="${1:-}"; shift 2>/dev/null
case "$CMD" in
  setup)  cmd_setup "$@" ;;
  run)    cmd_run "$@" ;;
  watch)  WATCH_ONLY=1 cmd_run "$@" ;;
  finish) cmd_finish "$@" ;;
  status) cmd_status "$@" ;;
  mapper_stats) mapper_stats "$@" ;;
  *) sed -n '2,27p' "$0"; exit 2 ;;
esac
