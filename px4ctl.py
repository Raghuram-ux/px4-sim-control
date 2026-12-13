#!/home/raghuram/px4-sim-control/.venv/bin/python
"""
px4ctl - control PX4 SITL (Gazebo) over MAVLink and read the simulated 2D lidar.

Examples:
  ./px4ctl.py status
  ./px4ctl.py lidar
  ./px4ctl.py takeoff --alt 2
  ./px4ctl.py goto --north 5 --east 0 --alt 2
  ./px4ctl.py land
  ./px4ctl.py demo            # lidar-guided approach to a spawned box

PX4's SITL offboard MAVLink link: UDP local 14580 <-> remote 14540 (instance 0).
The lidar is read directly from Gazebo transport (gz.msgs.LaserScan), so PX4
parameter changes are not required.
"""

import argparse
import math
import os
import select
import subprocess
import sys
import termios
import threading
import time
import tty

# gz Python bindings live in the dist-packages tree
sys.path.insert(0, "/usr/lib/python3/dist-packages")

from pymavlink import mavutil

try:
    from gz.transport import Node
    from gz.msgs import laserscan_pb2, entity_factory_pb2, boolean_pb2, entity_pb2
    HAVE_GZ = True
except Exception:  # pragma: no cover - lidar commands need this
    HAVE_GZ = False

# PX4 custom modes
PX4_MAIN_OFFBOARD = 6
PX4_MAIN_AUTO = 4
PX4_SUB_LOITER = 3
PX4_SUB_LAND = 6
PX4_SUB_RTL = 5

# SET_POSITION_TARGET_LOCAL_NED: position only
POSITION_ONLY_MASK = 0x0FF8
# body-frame velocity + yaw rate: ignore position/accel/force/yaw angle
BODY_VELOCITY_YAW_RATE_MASK = 0x05C7

# Keyboard teleop: a key is treated as held for this long (terminal autorepeat
# keeps refreshing it), then the axis decays back to zero.
KEY_TIMEOUT = 0.50
MAX_ACCEL = 2.0        # m/s^2
MAX_YAW_ACCEL = 3.0    # rad/s^2

BOX_NAME = "lidar_test_box"
BOX_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <pose>{x} {y} {z} 0 0 0</pose>
    <link name="link">
      <collision name="collision">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material>
          <ambient>0.8 0.2 0.2 1</ambient>
          <diffuse>0.8 0.2 0.2 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""

SECTORS = [
    ("front", 0.0, 30.0),
    ("front-left", 45.0, 30.0),
    ("left", 90.0, 30.0),
    ("back", 180.0, 30.0),
    ("right", -90.0, 30.0),
    ("front-right", -45.0, 30.0),
]


def fmt_dist(d):
    return "inf" if d is None else f"{d:.2f}m"


def find_lidar_topic():
    """Find a Gazebo 2D lidar scan topic in the running world."""
    try:
        out = subprocess.run(["gz", "topic", "-l"], capture_output=True,
                             text=True, timeout=5).stdout
        for line in out.splitlines():
            line = line.strip()
            if line.endswith("/lidar_2d_v2/scan"):
                return line
    except Exception:
        pass
    # fallback for the default PX4 world + x500_lidar_2d model
    return "/world/default/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan"


class Lidar:
    """Subscribes to the Gazebo 2D lidar and provides sector minimum ranges."""

    def __init__(self, topic=None):
        if not HAVE_GZ:
            raise RuntimeError("gz Python bindings not available")
        self.topic = topic or find_lidar_topic()
        self.world = (self.topic.split("/")[2]
                      if self.topic.startswith("/world/") else "default")
        self.node = Node()
        self._lock = threading.Lock()
        self._scan = None
        self.count = 0
        ok = self.node.subscribe(laserscan_pb2.LaserScan, self.topic, self._cb)
        if not ok:
            raise RuntimeError(f"failed to subscribe to {self.topic}")

    def _cb(self, msg):
        with self._lock:
            self._scan = msg
            self.count += 1
        return True

    def wait_scan(self, timeout=10.0):
        end = time.time() + timeout
        while time.time() < end:
            with self._lock:
                if self._scan is not None:
                    return True
            time.sleep(0.05)
        raise TimeoutError(f"no laser scan on {self.topic}")

    def snapshot(self):
        with self._lock:
            return self._scan

    def arc_min(self, center_deg, half_width_deg):
        """Closest valid range (m) inside an arc, or None."""
        scan = self.snapshot()
        if scan is None:
            return None
        best = None
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            if not (scan.range_min <= r <= scan.range_max):
                continue
            a = math.degrees(scan.angle_min + i * scan.angle_step)
            a = (a + 180.0) % 360.0 - 180.0
            diff = abs((a - center_deg + 180.0) % 360.0 - 180.0)
            if diff <= half_width_deg and (best is None or r < best):
                best = r
        return best

    def summary(self):
        return {name: self.arc_min(center, half) for name, center, half in SECTORS}

    def print_summary(self, prefix="lidar"):
        s = self.summary()
        parts = "  ".join(f"{k} {fmt_dist(v)}" for k, v in s.items())
        print(f"[{prefix}] {parts}")

    # -- world editing helpers -------------------------------------------------
    def _remove(self, name, entity_type=entity_pb2.Entity.MODEL):
        req = entity_pb2.Entity()
        req.name = name
        req.type = entity_type
        try:
            self.node.request(f"/world/{self.world}/remove", req, entity_pb2.Entity,
                              boolean_pb2.Boolean, 1500)
        except Exception:
            pass

    def spawn_box(self, x=8.0, y=0.0, z=1.5, size=(0.8, 0.8, 3.0),
                  name=BOX_NAME):
        self._remove(name)  # replace a leftover box from an earlier run
        req = entity_factory_pb2.EntityFactory()
        req.sdf = BOX_SDF.format(name=name, x=x, y=y, z=z,
                                 sx=size[0], sy=size[1], sz=size[2])
        req.name = name
        ok, rep = self.node.request(f"/world/{self.world}/create", req,
                                    entity_factory_pb2.EntityFactory,
                                    boolean_pb2.Boolean, 3000)
        if not ok or not rep.data:
            raise RuntimeError(f"failed to spawn {name}")
        print(f"[world] spawned {name} at gz ({x}, {y}, {z})")

    def remove_box(self, name=BOX_NAME):
        self._remove(name)
        print(f"[world] removed {name}")


class PX4:
    """Minimal PX4 offboard client: heartbeat, state, arm, modes, setpoints."""

    def __init__(self, port=14540):
        self.master = mavutil.mavlink_connection(
            f"udpin:0.0.0.0:{port}", source_system=250, source_component=190)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._target = None          # (north, east, down)
        self._kind = "position"      # "position" or "velocity"
        self._vel = (0.0, 0.0, 0.0, 0.0)  # vx, vy, vz, yaw_rate
        self._streaming = False
        self._status_msgs = []
        self._acks = {}
        self.state = {
            "pos": None, "yaw": 0.0, "mode": "?", "armed": False,
            "battery": None, "alt": 0.0,
        }
        self._rx_thread = None
        self._tx_thread = None

    # -- lifecycle -------------------------------------------------------------
    @staticmethod
    def _is_vehicle_heartbeat(msg):
        """True for the autopilot's own heartbeat, not a GCS/QGC one.

        PX4 forwards ground-station heartbeats onto the offboard link; QGC's
        heartbeat advertises MAV_AUTOPILOT_INVALID and must be ignored or it
        overwrites the vehicle state (and target system) with garbage.
        """
        return (msg is not None
                and msg.get_type() == "HEARTBEAT"
                and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID
                and msg.type != mavutil.mavlink.MAV_TYPE_GCS)

    def connect(self, timeout=15.0):
        print("[px4] waiting for vehicle heartbeat ...")
        hb = None
        end = time.time() + timeout
        while time.time() < end:
            msg = self.master.recv_match(type="HEARTBEAT", blocking=True,
                                         timeout=0.5)
            if self._is_vehicle_heartbeat(msg):
                hb = msg
                break
        if hb is None:
            raise TimeoutError("timeout waiting for PX4 heartbeat")
        self.master.target_system = hb.get_srcSystem()
        self.master.target_component = hb.get_srcComponent()
        with self._lock:
            self.state["mode"] = mavutil.mode_string_v10(hb)
            self.state["armed"] = bool(
                hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        print(f"[px4] connected (system {self.master.target_system})")
        self._request_intervals()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._tx_thread = threading.Thread(target=self._tx_loop, daemon=True)
        self._rx_thread.start()
        self._tx_thread.start()
        self.wait(lambda: self.state["pos"] is not None, 10.0,
                  "local position estimate")
        return self

    def close(self):
        self._stop.set()
        time.sleep(0.1)

    def _request_intervals(self):
        for msg_id, interval_us in ((32, 100000), (30, 200000), (147, 1000000),
                                    (1, 1000000), (330, 500000), (132, 500000)):
            self.master.mav.command_long_send(
                self.master.target_system, self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, interval_us, 0, 0, 0, 0, 0)

    def _rx_loop(self):
        while not self._stop.is_set():
            try:
                msg = self.master.recv_match(blocking=True, timeout=0.5)
            except Exception:
                continue
            if msg is None:
                continue
            msg_type = msg.get_type()
            with self._lock:
                if msg_type == "LOCAL_POSITION_NED":
                    self.state["pos"] = (msg.x, msg.y, msg.z)
                    self.state["alt"] = -msg.z
                elif msg_type == "ATTITUDE":
                    self.state["yaw"] = msg.yaw
                elif msg_type == "HEARTBEAT":
                    if self._is_vehicle_heartbeat(msg):
                        self.state["mode"] = mavutil.mode_string_v10(msg)
                        self.state["armed"] = bool(
                            msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                elif msg_type == "BATTERY_STATUS":
                    self.state["battery"] = msg.battery_remaining
                elif msg_type == "STATUSTEXT":
                    text = msg.text
                    if text:
                        self._status_msgs.append(text)
                        del self._status_msgs[:-20]
                elif msg_type == "COMMAND_ACK":
                    self._acks[msg.command] = msg.result

    def _tx_loop(self):
        last_hb = 0.0
        while not self._stop.is_set():
            now = time.time()
            if now - last_hb > 1.0:
                self.master.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = now
            with self._lock:
                kind = self._kind
                target = self._target
                vel = self._vel
                streaming = self._streaming
            if streaming:
                if kind == "velocity":
                    vx, vy, vz, yaw_rate = vel
                    self.master.mav.set_position_target_local_ned_send(
                        int(now * 1000) & 0xFFFFFFFF,
                        self.master.target_system, self.master.target_component,
                        mavutil.mavlink.MAV_FRAME_BODY_NED,
                        BODY_VELOCITY_YAW_RATE_MASK,
                        0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate)
                elif target is not None:
                    n, e, d = target
                    self.master.mav.set_position_target_local_ned_send(
                        int(now * 1000) & 0xFFFFFFFF,
                        self.master.target_system, self.master.target_component,
                        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                        POSITION_ONLY_MASK,
                        n, e, d, 0, 0, 0, 0, 0, 0, 0, 0)
            time.sleep(0.05)

    # -- helpers ---------------------------------------------------------------
    def _print_new_status(self):
        with self._lock:
            pending = self._status_msgs
            self._status_msgs = []
        for text in pending:
            print(f"[px4] {text}")

    def wait(self, predicate, timeout, what):
        end = time.time() + timeout
        while time.time() < end:
            self._print_new_status()
            # predicates (armed(), mode(), position()) do their own locking
            if predicate():
                return True
            time.sleep(0.05)
        self._print_new_status()
        raise TimeoutError(f"timeout waiting for {what}")

    def position(self):
        with self._lock:
            return self.state["pos"]

    def altitude(self):
        with self._lock:
            return self.state["alt"]

    def mode(self):
        with self._lock:
            return self.state["mode"]

    def armed(self):
        with self._lock:
            return self.state["armed"]

    def yaw(self):
        with self._lock:
            return self.state["yaw"]

    def set_target(self, north, east, alt):
        """Position setpoint; alt is positive-up metres (NED z = -alt)."""
        with self._lock:
            self._kind = "position"
            self._target = (north, east, -alt)

    def set_target_ned(self, north, east, down):
        with self._lock:
            self._kind = "position"
            self._target = (north, east, down)

    def set_velocity(self, vx, vy, vz, yaw_rate=0.0):
        """Body-frame velocity (m/s, forward/right/down) and yaw rate (rad/s)."""
        with self._lock:
            self._kind = "velocity"
            self._vel = (vx, vy, vz, yaw_rate)

    def start_stream(self):
        with self._lock:
            self._streaming = True

    def stop_stream(self):
        with self._lock:
            self._streaming = False

    def set_mode(self, main_mode, sub_mode=0):
        self.master.set_mode_px4(
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            main_mode, sub_mode)

    def wait_mode(self, name, timeout=6.0):
        self.wait(lambda: name in self.mode().upper(), timeout, f"mode {name}")

    def arm(self, timeout=20.0):
        with self._lock:
            self._acks.pop(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, None)
        print("[px4] arming ...")
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1, 0, 0, 0, 0, 0, 0)
        self.wait(self.armed, timeout, "arming")
        print("[px4] armed")

    def disarm(self):
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            0, 0, 0, 0, 0, 0, 0)

    def prepare_offboard(self):
        """Stream a hold setpoint at the current position."""
        if self.position() is None:
            raise RuntimeError("no position estimate")
        n, e, d = self.position()
        self.set_target_ned(n, e, d)
        self.start_stream()
        time.sleep(0.5)

    def wait_horizontal(self, north, east, tol=0.3, timeout=10.0):
        def close():
            pos = self.position()
            if pos is None:
                return False
            return math.hypot(pos[0] - north, pos[1] - east) <= tol
        self.wait(close, timeout, "waypoint")

    def wait_alt(self, alt, tol=0.3, timeout=20.0):
        self.wait(lambda: abs(self.altitude() - alt) <= tol, timeout, "altitude")

    def engage_offboard(self):
        self.prepare_offboard()
        self.set_mode(PX4_MAIN_OFFBOARD)
        self.wait_mode("OFFBOARD", 6.0)
        print("[px4] offboard active")

    def arm_and_engage_offboard(self):
        """Arm in LOITER first (proven PX4 sequence), then switch to OFFBOARD."""
        if not self.armed() and "LOITER" not in self.mode().upper():
            self.set_mode(PX4_MAIN_AUTO, PX4_SUB_LOITER)
            try:
                self.wait_mode("LOITER", 4.0)
            except TimeoutError:
                pass
        self.prepare_offboard()
        self.arm()
        self.set_mode(PX4_MAIN_OFFBOARD)
        self.wait_mode("OFFBOARD", 6.0)
        print("[px4] offboard active")

    def hold_loiter(self):
        self.set_mode(PX4_MAIN_AUTO, PX4_SUB_LOITER)
        self.wait_mode("LOITER", 6.0)
        self.stop_stream()

    def land(self, timeout=60.0):
        self.set_mode(PX4_MAIN_AUTO, PX4_SUB_LAND)
        self.wait_mode("LAND", 6.0)
        self.stop_stream()
        self.wait(lambda: not self.armed(), timeout, "landing/disarm")
        # PX4 can leave OFFBOARD as the disarmed mode; park it in LOITER
        if "LOITER" not in self.mode().upper():
            self.set_mode(PX4_MAIN_AUTO, PX4_SUB_LOITER)
            try:
                self.wait_mode("LOITER", 4.0)
            except TimeoutError:
                pass

    def status_line(self):
        pos = self.position() or (0, 0, 0)
        with self._lock:
            yaw = math.degrees(self.state["yaw"])
            battery = self.state["battery"]
        bat = "?" if battery is None else f"{battery}%"
        return (f"mode {self.mode()}  armed {self.armed()}  "
                f"N {pos[0]:+.2f}  E {pos[1]:+.2f}  alt {self.altitude():.2f}m  "
                f"yaw {yaw:+.1f}deg  battery {bat}")


class KeyboardTeleop:
    """Map key presses to body-frame velocity setpoints with decay."""

    KEYS = {
        "w": (0, +1), "s": (0, -1),     # forward/back
        "d": (1, +1), "a": (1, -1),     # right/left
        "f": (2, +1), "r": (2, -1),     # down/up
        "e": (3, +1), "q": (3, -1),     # yaw right/left
        "up": (0, +1), "down": (0, -1),
        "right": (3, +1), "left": (3, -1),
    }

    def __init__(self, px4, speed, vertical_speed, yaw_rate):
        self.px4 = px4
        self.scale = (speed, speed, vertical_speed, yaw_rate)
        self.value = [0.0, 0.0, 0.0, 0.0]
        self.until = [0.0, 0.0, 0.0, 0.0]
        self.out = [0.0, 0.0, 0.0, 0.0]
        self.last_tick = time.monotonic()

    def press(self, key):
        if key == "stop":
            self.until = [0.0, 0.0, 0.0, 0.0]
            return
        axis, sign = self.KEYS[key]
        self.value[axis] = sign * self.scale[axis]
        self.until[axis] = time.monotonic() + KEY_TIMEOUT

    def tick(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.1)
        self.last_tick = now
        target = [self.value[i] if now < self.until[i] else 0.0
                  for i in range(4)]
        for i in range(4):
            max_step = (MAX_YAW_ACCEL if i == 3 else MAX_ACCEL) * dt
            self.out[i] += max(-max_step, min(max_step, target[i] - self.out[i]))
        self.px4.set_velocity(*self.out)


def cmd_status(args, lidar):
    px4 = PX4(args.port).connect()
    time.sleep(1.0)
    print(px4.status_line())
    if lidar:
        lidar.wait_scan()
        lidar.print_summary()


def cmd_lidar(args, lidar):
    lidar.wait_scan()
    print(f"[lidar] topic {lidar.topic}")
    for _ in range(5):
        lidar.print_summary()
        time.sleep(0.5)


def cmd_takeoff(args, lidar):
    px4 = PX4(args.port).connect()
    px4.arm_and_engage_offboard()
    px4.set_target(px4.position()[0], px4.position()[1], args.alt)
    print(f"[px4] climbing to {args.alt:.1f} m")
    px4.wait_alt(args.alt)
    print(px4.status_line())
    px4.hold_loiter()
    print("[px4] holding in LOITER")


def cmd_goto(args, lidar):
    px4 = PX4(args.port).connect()
    if not px4.armed():
        raise RuntimeError("vehicle is not armed; run takeoff first")
    alt = args.alt if args.alt is not None else px4.altitude()
    px4.prepare_offboard()
    px4.set_mode(PX4_MAIN_OFFBOARD)
    px4.wait_mode("OFFBOARD", 6.0)
    print(f"[px4] flying to N {args.north:+.1f}  E {args.east:+.1f}  alt {alt:.1f}m")
    px4.set_target(args.north, args.east, alt)
    px4.wait_horizontal(args.north, args.east, tol=0.4, timeout=30.0)
    px4.wait_alt(alt, tol=0.4, timeout=10.0)
    print(px4.status_line())
    px4.hold_loiter()
    print("[px4] holding in LOITER")


def cmd_land(args, lidar):
    px4 = PX4(args.port).connect()
    if not px4.armed():
        print("[px4] already disarmed")
        return
    print("[px4] landing ...")
    px4.land()
    print(f"[px4] landed and disarmed ({px4.mode()})")


def cmd_rtl(args, lidar):
    px4 = PX4(args.port).connect()
    if not px4.armed():
        print("[px4] already disarmed")
        return
    px4.set_mode(PX4_MAIN_AUTO, PX4_SUB_RTL)
    px4.wait_mode("RTL", 6.0)
    px4.stop_stream()
    px4.wait(lambda: not px4.armed(), 120.0, "RTL/disarm")
    print("[px4] RTL complete, disarmed")


def cmd_demo(args, lidar):
    """Take off, approach a spawned box using the lidar, then land."""
    px4 = PX4(args.port).connect()
    if px4.armed():
        raise RuntimeError("demo needs the vehicle disarmed; run './px4ctl.py land' first")

    # Spawn the box 8 m ahead along the current heading.
    n0, e0, _ = px4.position()
    yaw = px4.yaw()
    d_n, d_e = math.cos(yaw), math.sin(yaw)
    box_n, box_e = n0 + 8.0 * d_n, e0 + 8.0 * d_e
    # Gazebo world is ENU: gz x == NED east, gz y == NED north
    lidar.spawn_box(x=box_e, y=box_n)
    time.sleep(1.0)

    alt = 1.5
    px4.arm_and_engage_offboard()
    px4.set_target(n0, e0, alt)
    print(f"[px4] climbing to {alt:.1f} m")
    px4.wait_alt(alt, tol=0.25)
    lidar.print_summary("lidar")
    print("[demo] box is straight ahead; approaching until lidar front <= 2.0 m")

    travel = 0.0
    step = 1.0
    while True:
        front = lidar.arc_min(0.0, 15.0)
        if front is not None and front <= 2.0:
            break
        if travel >= 6.5:
            print("[demo] approach limit reached without lidar trigger")
            break
        travel = min(travel + step, 6.5)
        px4.set_target(n0 + travel * d_n, e0 + travel * d_e, alt)
        px4.wait_horizontal(n0 + travel * d_n, e0 + travel * d_e,
                            tol=0.3, timeout=12.0)
        lidar.print_summary("lidar")

    pos = px4.position()
    front = lidar.arc_min(0.0, 15.0)
    print(f"[demo] stopped at N {pos[0]:+.2f} E {pos[1]:+.2f} alt {px4.altitude():.2f}m; "
          f"front lidar {fmt_dist(front)}")
    print(px4.status_line())
    time.sleep(2.0)
    print("[px4] landing ...")
    px4.land()
    print(f"[px4] landed and disarmed ({px4.mode()})")
    print(f"[world] {BOX_NAME} left in the world; remove with: ./px4ctl.py obstacle remove")


def cmd_obstacle(args, lidar):
    if args.action == "add":
        lidar.spawn_box(x=args.gx, y=args.gy)
    else:
        lidar.remove_box()


def cmd_keyboard(args, lidar):
    """Fly manually from the terminal: WASD/QE/RF, X to land."""
    if not sys.stdin.isatty():
        raise RuntimeError("keyboard control needs an interactive terminal")

    px4 = PX4(args.port).connect()
    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    raw = False
    try:
        if not px4.armed():
            print(f"[keyboard] arming and taking off to {args.alt:.1f} m ...")
            px4.arm_and_engage_offboard()
            n, e, _ = px4.position()
            px4.set_target(n, e, args.alt)
            px4.wait_alt(args.alt, tol=0.1)
        else:
            print("[keyboard] vehicle already armed; engaging offboard hold")
            px4.prepare_offboard()
            px4.set_mode(PX4_MAIN_OFFBOARD)
            px4.wait_mode("OFFBOARD", 6.0)

        teleop = KeyboardTeleop(px4, args.speed, args.vertical_speed,
                                args.yaw_rate)
        px4.set_velocity(0, 0, 0, 0)
        time.sleep(0.2)

        print("[keyboard] teleop ready - keep THIS terminal focused")
        print("[keyboard] keys are read from this window, not from QGroundControl")
        print("[keyboard] W/S forward/back   A/D strafe   Q/E yaw   R/F up/down")
        print("[keyboard] arrows: up/down forward/back, left/right yaw")
        print("[keyboard] space: stop   X: land and exit")

        tty.setcbreak(fd)
        termios.tcflush(fd, termios.TCIFLUSH)
        raw = True
        buf = b""
        last_status = 0.0
        last_key = ""
        while True:
            teleop.tick()
            r, _, _ = select.select([fd], [], [], 0.02)
            if r:
                buf += os.read(fd, 32)
                quit_now = False
                while buf:
                    if buf[0] == 0x1b:
                        if len(buf) < 3:
                            break
                        seq, buf = buf[:3], buf[3:]
                        arrow = {b"\x1b[A": "up", b"\x1b[B": "down",
                                 b"\x1b[C": "right", b"\x1b[D": "left"}.get(seq)
                        if arrow:
                            teleop.press(arrow)
                            last_key = arrow
                        continue
                    ch = chr(buf[0]).lower()
                    buf = buf[1:]
                    if ch in ("x", "\x03"):
                        quit_now = True
                        break
                    if ch == " ":
                        teleop.press("stop")
                        last_key = "space"
                    elif ch in KeyboardTeleop.KEYS:
                        teleop.press(ch)
                        last_key = ch.upper()
                    elif ch.isprintable():
                        print(f"\n[keyboard] unrecognized key {ch!r} "
                              f"(arrow keys also work)")
                if quit_now:
                    break
            now = time.monotonic()
            if now - last_status >= 0.5:
                out = teleop.out
                line = (f"{px4.mode()} armed {px4.armed()} "
                        f"alt {px4.altitude():.2f}m | "
                        f"fwd {out[0]:+.2f} right {out[1]:+.2f} "
                        f"up {-out[2]:+.2f} yaw {out[3]:+.2f}")
                if last_key:
                    line += f" | key {last_key}"
                sys.stdout.write("\r" + line + "    ")
                sys.stdout.flush()
                px4._print_new_status()
                last_status = now
    except KeyboardInterrupt:
        pass
    finally:
        if raw:
            try:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
            except Exception:
                pass
        print()
        if px4.armed():
            px4.set_velocity(0, 0, 0, 0)
            time.sleep(0.3)
            print("[keyboard] landing ...")
            try:
                px4.land()
                print("[keyboard] landed and disarmed")
            except Exception as exc:
                print(f"[keyboard] landing failed: {exc}")
        try:
            print(px4.status_line())
        except Exception:
            pass
        px4.close()


def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)
        sys.stderr.reconfigure(line_buffering=True)
    except Exception:
        pass

    parser = argparse.ArgumentParser(description="Control PX4 SITL + read Gazebo 2D lidar")
    parser.add_argument("--port", type=int, default=14540,
                        help="PX4 offboard UDP remote port (default 14540)")
    parser.add_argument("--topic", default=None, help="lidar scan topic override")
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("status", help="show vehicle state and lidar")
    p.set_defaults(func=cmd_status)

    p = sub.add_parser("lidar", help="sample the 2D lidar")
    p.set_defaults(func=cmd_lidar)

    p = sub.add_parser("takeoff", help="arm, take off, then hold")
    p.add_argument("--alt", type=float, default=2.0)
    p.set_defaults(func=cmd_takeoff)

    p = sub.add_parser("goto", help="fly to a local NED position")
    p.add_argument("--north", type=float, default=0.0)
    p.add_argument("--east", type=float, default=0.0)
    p.add_argument("--alt", type=float, default=None)
    p.set_defaults(func=cmd_goto)

    p = sub.add_parser("land", help="land and disarm")
    p.set_defaults(func=cmd_land)

    p = sub.add_parser("rtl", help="return to launch and land")
    p.set_defaults(func=cmd_rtl)

    p = sub.add_parser("demo", help="lidar-guided approach demo")
    p.set_defaults(func=cmd_demo)

    p = sub.add_parser("obstacle", help="spawn/remove the test box in Gazebo")
    p.add_argument("action", choices=["add", "remove"])
    p.add_argument("--gx", type=float, default=8.0, help="Gazebo x (metres)")
    p.add_argument("--gy", type=float, default=0.0, help="Gazebo y (metres)")
    p.set_defaults(func=cmd_obstacle)

    p = sub.add_parser("keyboard", help="fly manually with the keyboard")
    p.add_argument("--alt", type=float, default=1.5,
                   help="takeoff altitude in metres (default 1.5)")
    p.add_argument("--speed", type=float, default=1.0,
                   help="horizontal speed in m/s (default 1.0)")
    p.add_argument("--vertical-speed", type=float, default=0.5,
                   help="vertical speed in m/s (default 0.5)")
    p.add_argument("--yaw-rate", type=float, default=0.8,
                   help="yaw rate in rad/s (default 0.8)")
    p.set_defaults(func=cmd_keyboard)

    args = parser.parse_args()

    lidar = None
    if args.command in ("status", "lidar", "demo", "obstacle"):
        if not HAVE_GZ:
            print("error: gz Python bindings unavailable", file=sys.stderr)
            sys.stdout.flush()
            os._exit(1)
        lidar = Lidar(args.topic)

    try:
        args.func(args, lidar)
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(1)

    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)  # skip gz binding teardown (segfaults on this setup)


if __name__ == "__main__":
    main()
