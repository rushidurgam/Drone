"""Two interchangeable drones with the same interface.

SimDrone  - a simple point-mass drone used for the fast Python benchmarks and the offline demo.
MavDrone  - the simulated ArduPilot quadcopter running inside Mission Planner (SITL),
            controlled over MAVLink with pymavlink.

Interface used by the mission runner (all positions in local metres north/east of home):
    start_route(waypoints)   first route (MavDrone: uploaded as a mission, flown in AUTO)
    reroute(waypoints)       repaired route (MavDrone: switches to GUIDED)
    goto(n, e)               fly towards a point (used in GUIDED / simulation)
    position()               -> (north, east)
    step(dt)                 advance one control period
    now()                    mission clock in seconds
    finish(success)          land / clean up
"""
from __future__ import annotations

import math
import time

from . import config as C

EARTH_M_PER_DEG = 111320.0


# =====================================================================
class SimDrone:
    """Point-mass drone flying straight towards its target at constant speed."""

    guided = True

    def __init__(self, start_ne=(0.0, 0.0), speed=C.DRONE_SPEED_MS):
        self.n, self.e = start_ne
        self.speed = speed
        self.target = start_ne
        self.t = 0.0

    def start_route(self, waypoints):
        pass

    def reroute(self, waypoints):
        pass

    def goto(self, n, e):
        self.target = (n, e)

    def position(self):
        return (self.n, self.e)

    def step(self, dt):
        dn, de = self.target[0] - self.n, self.target[1] - self.e
        d = math.hypot(dn, de)
        move = self.speed * dt
        if d <= move:
            self.n, self.e = self.target
        else:
            self.n += dn / d * move
            self.e += de / d * move
        self.t += dt

    def now(self):
        return self.t

    def finish(self, success):
        pass


# =====================================================================
class MavDrone:
    """ArduPilot SITL quadcopter (started by Mission Planner) controlled through pymavlink."""

    def __init__(self, connection=C.DEFAULT_CONNECTION, alt=C.FLIGHT_ALT_M, speed=C.DRONE_SPEED_MS, log=print):
        from pymavlink import mavutil  # imported here so the offline parts work without pymavlink
        self.mavutil = mavutil
        self.log = log
        self.alt = alt
        self.speed = speed
        self.log(f"Connecting to {connection} ...")
        self.m = mavutil.mavlink_connection(connection, source_system=255, source_component=191)
        self.m.wait_heartbeat(timeout=60)
        self.log(f"Heartbeat from system {self.m.target_system}, component {self.m.target_component}")
        self._request_streams()
        self.home_lat = self.home_lon = None
        self.lat = self.lon = self.rel_alt = None
        self.guided = False
        self.t0 = None          # simulator time (s) when the route started
        self.sim_time = None    # simulator clock from time_boot_ms, so a sped-up simulation stays consistent
        self.speedup = 1.0
        self.mission_seq = 0

    # ---------- low level ----------
    def _request_streams(self):
        mav = self.mavutil.mavlink
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            mav.MAV_DATA_STREAM_ALL, 5, 1)
        for msg_id, hz in [(mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10), (mav.MAVLINK_MSG_ID_HEARTBEAT, 2)]:
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def _drain(self):
        """Read all waiting messages; keep the newest position and mission progress."""
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                break
            t = msg.get_type()
            if t == "GLOBAL_POSITION_INT":
                self.lat, self.lon, self.rel_alt = msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1000.0
                self.sim_time = msg.time_boot_ms / 1000.0
            elif t == "MISSION_CURRENT":
                self.mission_seq = msg.seq
            elif t == "STATUSTEXT":
                self.log(f"[drone] {msg.text}")

    def _vehicle_heartbeat(self, timeout=2):
        """Next HEARTBEAT from the drone itself (ignores Mission Planner's own heartbeats that get forwarded)."""
        end = time.time() + timeout
        while time.time() < end:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=max(0.1, end - time.time()))
            if hb is None:
                return None
            if hb.get_srcSystem() == self.m.target_system and hb.type != self.mavutil.mavlink.MAV_TYPE_GCS:
                return hb
        return None

    def _armed(self, timeout=3):
        hb = self._vehicle_heartbeat(timeout)
        return None if hb is None else bool(hb.base_mode & self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def wait_position(self, timeout=120):
        self.log("Waiting for a GPS position from the simulated drone ...")
        end = time.time() + timeout
        while time.time() < end:
            msg = self.m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
            if msg and msg.lat != 0:
                self.lat, self.lon, self.rel_alt = msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1000.0
                self.sim_time = msg.time_boot_ms / 1000.0
                self.home_lat, self.home_lon = self.lat, self.lon
                self.log(f"Home = {self.home_lat:.7f}, {self.home_lon:.7f}")
                return
        raise TimeoutError("No GPS position received. Is the Mission Planner simulation running?")

    def local_to_gps(self, n, e):
        lat = self.home_lat + n / EARTH_M_PER_DEG
        lon = self.home_lon + e / (EARTH_M_PER_DEG * math.cos(math.radians(self.home_lat)))
        return lat, lon

    def gps_to_local(self, lat, lon):
        n = (lat - self.home_lat) * EARTH_M_PER_DEG
        e = (lon - self.home_lon) * EARTH_M_PER_DEG * math.cos(math.radians(self.home_lat))
        return n, e

    def set_mode(self, name, timeout=10):
        mapping = self.m.mode_mapping()
        mode_id = mapping[name]
        end = time.time() + timeout
        while time.time() < end:
            self.m.set_mode(mode_id)
            hb = self._vehicle_heartbeat(1.5)
            if hb and hb.custom_mode == mode_id:
                self.log(f"Mode -> {name}")
                return True
        self.log(f"WARNING: could not confirm mode {name}")
        return False

    def arm(self, timeout=120):
        self.log("Arming (waiting for the autopilot's pre-arm checks to pass) ...")
        end = time.time() + timeout
        while time.time() < end:
            self.m.arducopter_arm()
            t_end = time.time() + 3
            while time.time() < t_end:
                hb = self.m.recv_match(type=["HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=1)
                if hb is None:
                    continue
                if hb.get_type() == "STATUSTEXT":
                    if "PreArm" in hb.text or "Arm" in hb.text:
                        self.log(f"[drone] {hb.text}")
                    continue
                if hb.get_srcSystem() != self.m.target_system or hb.type == self.mavutil.mavlink.MAV_TYPE_GCS:
                    continue
                if hb.base_mode & self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                    self.log("Armed")
                    return
        raise TimeoutError("Could not arm the drone")

    def takeoff(self, timeout=60):
        mav = self.mavutil.mavlink
        self.log(f"Taking off to {self.alt:.0f} m ...")
        start_alt = self.rel_alt or 0.0
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, self.alt)
        end = time.time() + timeout
        while time.time() < end:
            msg = self.m.recv_match(type=["GLOBAL_POSITION_INT", "COMMAND_ACK"], blocking=True, timeout=1)
            if msg and msg.get_type() == "COMMAND_ACK":
                if msg.command == mav.MAV_CMD_NAV_TAKEOFF and msg.result != mav.MAV_RESULT_ACCEPTED:
                    self.log(f"Take-off command not accepted (result {msg.result})")
                    raise TimeoutError("take-off refused")
                continue
            if msg:
                self.rel_alt = msg.relative_alt / 1000.0
                self.sim_time = msg.time_boot_ms / 1000.0
                if self.rel_alt - start_alt >= 0.9 * self.alt:
                    self.log(f"Reached {self.rel_alt:.1f} m")
                    return
        raise TimeoutError("Take-off did not reach the target altitude")

    def set_speed(self):
        mav = self.mavutil.mavlink
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mav.MAV_CMD_DO_CHANGE_SPEED, 0, 1, self.speed, -1, 0, 0, 0, 0)
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component, b"WPNAV_SPEED",
                                  self.speed * 100.0, mav.MAV_PARAM_TYPE_REAL32)

    def _upload(self, items, mission_type):
        """MAVLink mission protocol: send COUNT, answer each REQUEST, wait for ACK."""
        mav = self.mavutil.mavlink
        ts, tc = self.m.target_system, self.m.target_component
        self.m.mav.mission_count_send(ts, tc, len(items), mission_type)
        end = time.time() + 20
        while time.time() < end:
            msg = self.m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], blocking=True, timeout=3)
            if msg is None:
                continue
            if getattr(msg, "mission_type", mission_type) != mission_type:
                continue
            if msg.get_type() == "MISSION_ACK":
                ok = msg.type == mav.MAV_MISSION_ACCEPTED
                if not ok:
                    self.log(f"WARNING: upload rejected (code {msg.type})")
                return ok
            seq = msg.seq
            frame, cmd, p1, lat, lon, z = items[seq]
            self.m.mav.mission_item_int_send(ts, tc, seq, frame, cmd, 0, 1, p1, 0, 0, 0,
                                             int(lat * 1e7), int(lon * 1e7), z, mission_type)
        self.log("WARNING: upload timed out")
        return False

    # ---------- geofences (for display; FENCE_ENABLE is left unchanged) ----------
    def upload_fences(self, polygons_local):
        mav = self.mavutil.mavlink
        items = []
        for _kind, corners in polygons_local:
            for n, e in corners:
                lat, lon = self.local_to_gps(n, e)
                items.append((mav.MAV_FRAME_GLOBAL, mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, len(corners), lat, lon, 0))
        if not items:
            return
        ok = self._upload(items, mav.MAV_MISSION_TYPE_FENCE)
        self.log(f"Uploaded {len(polygons_local)} exclusion geofences" + ("" if ok else " (not accepted)"))

    # ---------- interface used by the mission runner ----------
    def wait_until_landed(self, timeout=180):
        """If a previous flight is still in the air / landing, wait until the drone has landed and disarmed."""
        if not self._armed(5):
            return
        self.log("The drone is still flying from the previous run - landing it first ...")
        self.set_mode("LAND")
        end = time.time() + timeout
        while time.time() < end:
            if self._armed(3) is False:
                self.log("Landed and disarmed")
                time.sleep(2)
                return
        raise TimeoutError("The drone did not land")

    def prepare(self):
        self.wait_until_landed()
        self.wait_position()

    def disarm(self):
        self.m.arducopter_disarm()
        end = time.time() + 10
        while time.time() < end and self._armed(2):
            self.m.arducopter_disarm()

    def take_off(self):
        for attempt in range(3):
            self.set_mode("GUIDED")
            self.arm()
            try:
                self.takeoff(timeout=40)
                self.set_speed()
                return
            except TimeoutError:
                self.log("Take-off was refused - disarming and trying again ...")
                self.disarm()
                time.sleep(2)
        raise TimeoutError("Could not take off")

    def start_route(self, waypoints_local):
        """Upload the route as a mission and fly it in AUTO mode."""
        mav = self.mavutil.mavlink
        rel = mav.MAV_FRAME_GLOBAL_RELATIVE_ALT
        items = [(mav.MAV_FRAME_GLOBAL, mav.MAV_CMD_NAV_WAYPOINT, 0, self.home_lat, self.home_lon, 0)]  # seq 0 = home
        for n, e in waypoints_local[1:]:
            lat, lon = self.local_to_gps(n, e)
            items.append((rel, mav.MAV_CMD_NAV_WAYPOINT, 0, lat, lon, self.alt))
        ok = self._upload(items, mav.MAV_MISSION_TYPE_MISSION)
        self.log(f"Uploaded mission with {len(items) - 1} waypoints" + ("" if ok else " (FAILED)"))
        if ok:
            self.m.mav.mission_set_current_send(self.m.target_system, self.m.target_component, 1)
            self.set_mode("AUTO")
            self.guided = False
        else:
            self.set_mode("GUIDED")
            self.guided = True
        msg = self.m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=3)
        if msg:
            self.sim_time = msg.time_boot_ms / 1000.0
        self._drain()
        self.t0 = self.sim_time if self.sim_time is not None else 0.0

    def reroute(self, waypoints_local):
        if not self.guided:
            self.set_mode("GUIDED")
            self.guided = True

    def goto(self, n, e):
        lat, lon = self.local_to_gps(n, e)
        self.m.mav.set_position_target_global_int_send(
            0, self.m.target_system, self.m.target_component,
            self.mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b110111111000,
            int(lat * 1e7), int(lon * 1e7), self.alt, 0, 0, 0, 0, 0, 0, 0, 0)

    def position(self):
        self._drain()
        return self.gps_to_local(self.lat, self.lon)

    def step(self, dt):
        time.sleep(dt / self.speedup)

    def now(self):
        if self.t0 is None or self.sim_time is None:
            return 0.0
        return max(0.0, self.sim_time - self.t0)

    def set_speedup(self, factor):
        """Run the simulator faster than real time (SITL parameter SIM_SPEEDUP)."""
        self.speedup = max(1.0, float(factor))
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component, b"SIM_SPEEDUP",
                                  self.speedup, self.mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        self.log(f"Simulation speed x{self.speedup:g}")

    def finish(self, success):
        self.set_mode("LAND" if success else "RTL")
