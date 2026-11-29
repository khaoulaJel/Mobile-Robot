#!/bin/bash
# ONE COMMAND for the real robot:   bash robot.sh guide   (walks through the whole test day, step by step)
#
# Single commands. Run in WSL, after pi_setup.sh and laptop_setup.sh have been run for the present addresses.
#
#   bash robot.sh                 start what is not running, run the whole test series, make and open the report
#   bash robot.sh quick           the same with a short series
#   bash robot.sh pi2             the heading pi/2 six times from different angles (--compare adds plain P)
#   bash robot.sh identify turn   measure how far short pulses really move the robot
#   bash robot.sh turn 20         one test (also: drive 0.2 | heading 90, with --controller basic, --set heading.kp=1.5, --note x)
#   bash robot.sh path square --controller stop_turn      one path (path shapes = list; path series --shapes a,b)
#   bash robot.sh campaign        GUIDED: heading comparison, camera calibration, path tuning, decision
#   bash robot.sh decide          apply the fixed decision rules to the logged runs
#   bash robot.sh lookahead --shapes square --values 0.06,0.1,0.14
#   bash robot.sh camera sheets|video|compare|calibrate ...
#   bash robot.sh pid             P, PI, PID and PD+pulses on the same pi/2 turns, shuffled (about 18 minutes)
#   bash robot.sh lidar           is /scan and the map position ready?  (moves nothing)
#   bash robot.sh reset           odometry back to zero (restarts the driver and the laptop programs, then checks)
#   bash robot.sh results         rebuild and open the report
#   bash robot.sh status          is everything running and is exactly one robot visible?  (moves nothing)
#   bash robot.sh start           start the Pi driver and the laptop programs               (moves nothing)
#   bash robot.sh stop            stop the controllers, the laptop programs and the Pi driver
#
# The Pi address is the first peer in ~/cdds.xml; the login key is ~/.ssh/robot_key.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# ROS 2 Humble needs the system Python. A terminal with conda active ("(base)") would give it conda's, which cannot load
# rclpy: take conda out of the search path for this script and everything it starts (your terminal is not changed).
PATH=$(printf '%s' "$PATH" | tr ':' '\n' | grep -vi conda | paste -sd: -)
export PATH
unset PYTHONHOME CONDA_PREFIX CONDA_DEFAULT_ENV
source "$HOME/robot_env.sh" || { echo "~/robot_env.sh missing: run laptop_setup.sh <PI_IP> first" >&2; exit 1; }
export ROBOT_LOGBOOK="${ROBOT_LOGBOOK:-$HOME/robot_logbook}"
PI_IP=$(grep -oE 'Peer address="[0-9.]+"' "$HOME/cdds.xml" | head -1 | grep -oE '[0-9]+(\.[0-9]+){3}')
LAPTOP_IP=$(grep -oE 'NetworkInterface address="[0-9.]+"' "$HOME/cdds.xml" | grep -oE '[0-9]+(\.[0-9]+){3}')
# the login name on the robot: ubuntu on our own robot; the file ~/robot_user holds another one (e.g. the professor's)
PI_USER=$(cat "$HOME/robot_user" 2>/dev/null || echo ubuntu)
on_pi() { ssh -n -i "$HOME/.ssh/robot_key" -o BatchMode=yes -o ConnectTimeout=8 "$PI_USER@$PI_IP" "$@"; }

# a robot that was NOT prepared with pi_setup.sh (the professor's): start the driver it already has. Nothing is written in
# its home folder: the network settings go in the environment of that one process; its log is /tmp/lab3_driver.log
driver_command() {
    local xml="<CycloneDDS><Domain id=\"any\"><General><Interfaces><NetworkInterface address=\"$PI_IP\"/></Interfaces><AllowMulticast>spdp</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex><Peers><Peer address=\"$LAPTOP_IP\"/><Peer address=\"$PI_IP\"/></Peers></Discovery></Domain></CycloneDDS>"
    cat <<EOF
if [ -x "\$HOME/start_robot.sh" ]; then
    setsid nohup bash "\$HOME/start_robot.sh" > /tmp/lab3_driver.log 2>&1 < /dev/null &
    exit 0
fi
L=\$(find "\$HOME" -maxdepth 7 -name hardware.launch.py -path "*install*articubot_one*" 2>/dev/null | sort)
PICK=\$(echo "\$L" | grep "/CC_robot_ws/" | head -1); [ -n "\$PICK" ] || PICK=\$(echo "\$L" | head -1)
[ -n "\$PICK" ] || { echo "no built robot driver (articubot_one) found on the robot" >&2; exit 1; }
export WS="\${PICK%%/install/*}" ARG=
if grep -q "DeclareLaunchArgument(.lidar." "\$PICK"; then [ -e /dev/ttyUSB0 ] && ARG=lidar:=true || ARG=lidar:=false; fi
echo "driver workspace: \$WS \$ARG"
export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0 CYCLONEDDS_URI='$xml'
setsid nohup bash -c 'source /opt/ros/humble/setup.bash; source "\$WS/install/setup.bash"; exec ros2 launch articubot_one hardware.launch.py \$ARG' > /tmp/lab3_driver.log 2>&1 < /dev/null &
EOF
}

start() {
    if ! hostname -I | tr ' ' '\n' | grep -qx "$LAPTOP_IP"; then
        echo "This laptop no longer has the address $LAPTOP_IP: join the robot's network (hotspot, VPN off)," >&2
        echo "or run laptop_setup.sh and pi_setup.sh again with the new addresses." >&2
        exit 1
    fi
    if ! on_pi true; then
        echo "Cannot log in to the Pi at $PI_IP: is it powered and on the same network?" >&2
        exit 1
    fi
    if on_pi 'pgrep -f "[r]os2_control_node" > /dev/null'; then echo "Pi driver: already running"; else
        echo "Pi driver: starting"
        on_pi "$(driver_command)" || exit 1
        if ! on_pi 'for i in $(seq 1 60); do pgrep -f "[r]os2_control_node" > /dev/null && exit 0; sleep 1; done; exit 1'; then
            echo "The Pi driver did not start. See /tmp/lab3_driver.log on the robot." >&2
            exit 1
        fi
    fi
    if pgrep -f "[t]wist_mux/twist_mux" > /dev/null; then echo "laptop programs: already running"; else
        echo "laptop programs: starting"
        setsid nohup bash "$HOME/start_laptop_stack.sh" > "$HOME/laptop_stack.log" 2>&1 < /dev/null &
    fi
}

status() {
    echo "Pi $PI_IP, laptop $LAPTOP_IP, ROS domain $ROS_DOMAIN_ID"
    on_pi 'ls /dev/ttyACM0 > /dev/null 2>&1 && echo "Arduino: seen" || echo "Arduino: NOT SEEN"; ls /dev/ttyUSB0 > /dev/null 2>&1 && echo "LiDAR: seen" || echo "LiDAR: not connected"; pgrep -f "[r]os2_control_node" > /dev/null && echo "Pi driver: running" || echo "Pi driver: NOT running"'
    pgrep -f "[t]wist_mux/twist_mux" > /dev/null && echo "laptop programs: running" || echo "laptop programs: NOT running"
    echo "waiting for odometry ..."
    for _ in 1 2 3 4 5 6; do
        INFO=$(timeout 25 ros2 topic info /diff_cont/odom --no-daemon --spin-time 6 2>/dev/null)
        N=$(echo "$INFO" | awk '/Publisher count/ {print $3}')
        [ "${N:-0}" != "0" ] && break
    done
    case "${N:-0}" in
        1) echo "odometry publishers: 1  (good: exactly one robot)" ;;
        0) echo "odometry publishers: 0  (see ~/robot_driver.log on the Pi and ~/laptop_stack.log here)"; return 1 ;;
        *) echo "odometry publishers: $N  (STOP: more than one robot on this domain)"; return 1 ;;
    esac
}

# Reset the odometry: restart the robot driver (its position and heading start again at zero) AND the laptop programs
# (the map must not keep the old odometry). "heading 90" then means 90 deg left of the way the robot faces NOW.
# The series that use absolute headings do it by themselves; NO_RESET=1 switches that off.
reset_odometry() {
    if pgrep -f "lib/lab3_controllers/[a-z_]*_controller" > /dev/null; then
        echo "a controller is running: stop it before resetting the odometry" >&2
        return 1
    fi
    echo "resetting the odometry: keep the robot STILL (about 1 minute)"
    bash "$HERE/robot.sh" stop || return 1
    if on_pi 'pgrep -f "[r]os2_control_node" > /dev/null'; then
        echo "the old driver is still running on the robot: odometry NOT reset" >&2
        return 1
    fi
    start || return 1
    /usr/bin/python3 "$HERE/odom_zero.py"
}
fresh() {          # used before a series: reset, unless switched off
    if [ "${NO_RESET:-0}" = 1 ]; then start; else reset_odometry; fi
}

open_report() {
    local f="$ROBOT_LOGBOOK/report.html"
    [ -f "$f" ] && command -v explorer.exe > /dev/null && explorer.exe "$(wslpath -w "$f")"
    return 0
}

tool() { /usr/bin/python3 "$HERE/robot_test.py" "$@"; }

CMD="${1:-all}"
[ $# -gt 0 ] && shift
case "$CMD" in
    all)     fresh && status && { tool suite "$@"; open_report; } ;;
    quick)   fresh && status && { tool suite --quick "$@"; open_report; } ;;
    pi2)     fresh && status && { tool pi2 "$@"; open_report; } ;;
    pid)     fresh && status && { tool pid "$@"; /usr/bin/python3 "$HERE/decide.py"; open_report; } ;;   # P, PI, PID, PD+pulses
    decide)  /usr/bin/python3 "$HERE/decide.py" ;;                          # the fixed rules applied to the logbook
    lookahead) start && /usr/bin/python3 "$HERE/robot_path.py" lookahead "$@" ;;
    camera)  /usr/bin/python3 "$HERE/camera_truth.py" "$@" ;;                # independent measurement from a phone film
    campaign) /usr/bin/python3 "$HERE/robot_guide.py" campaign ;;           # the guided P-controller campaign
    reset)   reset_odometry ;;
    clock)   /usr/bin/python3 "$HERE/robot_clock.py" ;;                      # laptop against robot, directly
    scantime)                                       # scan and odometry stamps judged on the robot's own clock (read only)
        { cat <<'EOF'
p=$(pgrep -f "[l]dlidar_stl_ros2_node" | head -1)
[ -n "$p" ] || { echo "the LiDAR program is not running on the robot"; exit 1; }
for v in ROS_DOMAIN_ID RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY CYCLONEDDS_URI; do
    x=$(tr "\0" "\n" < /proc/$p/environ | sed -n "s/^$v=//p"); [ -n "$x" ] && export "$v=$x"
done
source /opt/ros/humble/setup.bash
exec python3 -
EOF
        } > /tmp/lab3_scantime.sh
        { printf 'bash -c %q <<"PYEND"\n' "$(tr -d '\r' < /tmp/lab3_scantime.sh)"; tr -d '\r' < "$HERE/pi_scantime.py"; echo PYEND; } |
            ssh -i "$HOME/.ssh/robot_key" -o BatchMode=yes -o ConnectTimeout=8 "$PI_USER@$PI_IP" 'bash -s' ;;
    turn|drive|heading) start && tool "$CMD" "$@"; code=$?; [ -f "$ROBOT_LOGBOOK/logbook.csv" ] && tool report > /dev/null; exit $code ;;
    results) tool report && open_report ;;
    identify) start && /usr/bin/python3 "$HERE/robot_identify.py" "$@" ;;   # how far each short command really moves it
    show|hand) tool "$CMD" "$@" ;;
    guide)   /usr/bin/python3 "$HERE/robot_guide.py" ;;
    path)    if [ "${1:-}" = shapes ]; then /usr/bin/python3 "$HERE/robot_path.py" shapes; else
                 start && { /usr/bin/python3 "$HERE/robot_path.py" "$@"; code=$?; exit $code; }; fi ;;
    lidar)   start && /usr/bin/python3 "$HERE/lidar_check.py" ;;
    status)  status ;;
    start)   start && status ;;
    stop)
        pkill -TERM -f "lib/lab3_controllers/[p]_controller"; pkill -TERM -f "lib/lab3_controllers/[r]eference_controller"; sleep 1
        # a launch started in the background ignores Ctrl+C signals: end its whole process group
        END='for p in $(pgrep -f "$1"); do kill -TERM -- -$(ps -o pgid= -p $p | tr -d " ") 2>/dev/null; done'
        bash -c "$END" end "[d]esktop.launch.py"
        on_pi "bash -c '$END' end '[h]ardware.launch.py'"
        sleep 5
        pgrep -f "[t]wist_mux/twist_mux" > /dev/null && echo "laptop programs: still running" || echo "laptop programs: stopped"
        on_pi 'pgrep -f "[r]os2_control_node" > /dev/null && echo "Pi driver: still running" || echo "Pi driver: stopped"' ;;
    *) sed -n 2,28p "$HERE/robot.sh"; exit 2 ;;
esac
