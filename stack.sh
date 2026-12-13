#!/bin/bash
# Start/stop the integrated PX4 SITL (Gazebo) + QGroundControl stack.
#
# QGroundControl needs no manual link setup: PX4's GCS MAVLink instance
# sends to 127.0.0.1:14550 (QGC's default UDP auto-connect) and receives
# on local port 18570.
set -u

HOME_DIR=${HOME}
SIM_DIR=$HOME_DIR/PX4-Autopilot
QGC_APP=$HOME_DIR/Applications/QGroundControl.AppImage
QGC_BIN=/usr/bin/QGroundControl   # inside the AppImage mount, as a cmdline match
RUN_DIR=$HOME_DIR/px4-sim-control/.run
LOG_DIR=$HOME_DIR/px4-sim-control/logs
SIM_LOG=$LOG_DIR/px4-sitl.log
QGC_LOG=$LOG_DIR/qgroundcontrol.log
FIFO=$RUN_DIR/px4-stdin.fifo
STATE=$RUN_DIR/stack-managed
MODEL=gz_x500_lidar_2d
export PX4_GZ_WORLD=${PX4_GZ_WORLD:-neighborhood}

px4_running() { pgrep -f "$SIM_DIR/build/px4_sitl_default/bin/px4" >/dev/null 2>&1; }
gz_running()  { pgrep -f 'gz-sim-main' >/dev/null 2>&1; }

qgc_running() {
	local pid state
	for pid in $(pgrep -f "$QGC_BIN" 2>/dev/null); do
		state=$(ps -o stat= -p "$pid" 2>/dev/null) || continue
		case $state in Z*) continue ;; esac
		return 0
	done
	return 1
}

wait_grep() { # wait_grep <pattern> <file> <seconds>
	local pattern=$1 file=$2 seconds=$3 i
	for ((i = 0; i < seconds; i++)); do
		grep -aq "$pattern" "$file" 2>/dev/null && return 0
		sleep 1
	done
	return 1
}

wait_stop() { # wait_stop <function> <seconds>
	local fn=$1 seconds=$2 i
	for ((i = 0; i < seconds; i++)); do
		"$fn" || return 0
		sleep 1
	done
	return 1
}

start() {
	mkdir -p "$RUN_DIR" "$LOG_DIR"
	local started_sim=0 managed=0

	[ -f "$STATE" ] && managed=1

	if px4_running; then
		echo "PX4 SITL + Gazebo already running"
	else
		started_sim=1
		managed=1
		# A stdin that never reaches EOF keeps the pxh shell from
		# spam-looping its prompt when there is no TTY.
		rm -f "$FIFO"
		mkfifo -m 600 "$FIFO"
		setsid bash -c '
			set -e
			source "$1/px4-venv/bin/activate"
			source /opt/ros/lyrical/setup.bash
			export Python3_EXECUTABLE="$1/px4-venv/bin/python3"
			export PYTHON_EXECUTABLE="$1/px4-venv/bin/python3"
			cd "$1/PX4-Autopilot"
			exec 3<>"$2"
			exec make px4_sitl "$3" <&3
		' _ "$HOME_DIR" "$FIFO" "$MODEL" >"$SIM_LOG" 2>&1 < /dev/null &
		touch "$STATE"
		echo "PX4 SITL + Gazebo [$PX4_GZ_WORLD] starting (log: $SIM_LOG)"
	fi

	if qgc_running; then
		echo "QGroundControl already running"
	else
		setsid "$QGC_APP" >"$QGC_LOG" 2>&1 < /dev/null &
		echo "QGroundControl starting (log: $QGC_LOG)"
	fi

	if ((managed)); then
		if ((started_sim)) && ! wait_grep 'Startup script returned successfully' "$SIM_LOG" 90; then
			echo "ERROR: PX4 startup did not complete; see $SIM_LOG" >&2
			return 1
		fi
		if ! wait_grep 'partner IP' "$SIM_LOG" 60; then
			echo "PX4 is up, but no GCS heartbeat was seen." >&2
			echo "Check that QGroundControl is running and its UDP auto-connect is enabled." >&2
			return 1
		fi
		echo "Integrated: QGroundControl is linked to PX4 SITL over MAVLink."
	else
		echo "PX4 and QGroundControl are running (link not verified: sim not managed by this script)."
	fi
}

stop() {
	if px4_running; then
		echo "Stopping PX4 ..."
		pkill -INT -f "$SIM_DIR/build/px4_sitl_default/bin/px4" 2>/dev/null
		wait_stop px4_running 10 || pkill -TERM -f "$SIM_DIR/build/px4_sitl_default/bin/px4" 2>/dev/null
	fi
	pkill -TERM -f 'gz-sim-main' 2>/dev/null
	pkill -TERM -f 'gz-sim-gui-client' 2>/dev/null
	pkill -TERM -f 'make px4_sitl' 2>/dev/null
	if qgc_running; then
		echo "Stopping QGroundControl ..."
		pkill -TERM -f "$QGC_BIN" 2>/dev/null
		wait_stop qgc_running 10 || pkill -KILL -f "$QGC_BIN" 2>/dev/null
		wait_stop qgc_running 5
	fi
	pkill -TERM -f "$QGC_APP" 2>/dev/null
	local i=0
	while gz_running && ((i++ < 5)); do sleep 1; done
	rm -f "$FIFO" "$STATE"
	echo "Stopped."
}

status() {
	if px4_running; then
		echo "PX4 SITL:       running"
	else
		echo "PX4 SITL:       stopped"
	fi
	if gz_running; then
		echo "Gazebo:         running"
		local world
		world=$(gz topic -l 2>/dev/null | grep -m1 -e '^/world/.*/clock' | sed 's|/world/||; s|/clock||')
		echo "Gazebo world:   ${world:-unknown}"
	else
		echo "Gazebo:         stopped"
	fi
	if qgc_running; then
		echo "QGroundControl: running"
	else
		echo "QGroundControl: stopped"
	fi
	if grep -aq 'partner IP' "$SIM_LOG" 2>/dev/null; then
		echo "MAVLink:        GCS heartbeat seen (QGC linked)"
	else
		echo "MAVLink:        no GCS heartbeat logged"
	fi
}

case ${1:-start} in
	start)  start ;;
	stop)   stop ;;
	restart) stop; start ;;
	status) status ;;
	*) echo "usage: $0 {start|stop|restart|status}" >&2; exit 2 ;;
esac
