"""The child's flight logic, as the ESP32-C6 firmware ran it (child/firmware/main/main.c,
no longer used).

No ROS and no MAVLink here. FlightLogic takes the GCS's commands and the time, and returns
what to send to PX4 as actions, so it can be tested on its own (test/test_flight.py):

    ('setpoint', x, y, z_ned, yaw)   SET_POSITION_TARGET_LOCAL_NED; yaw None = position only
    ('velocity', vx, vy, vz, yaw_rate)   SET_POSITION_TARGET_LOCAL_NED: velocity (NED, m/s) and
                                     yaw rate (rad/s, clockwise)
    ('mode', custom_mode)            SET_MODE (PX4_MODE_OFFBOARD or PX4_MODE_STABILIZED)
    ('arm', True | False)            MAV_CMD_COMPONENT_ARM_DISARM
    ('kill',)                        MAV_CMD_COMPONENT_ARM_DISARM, force (motors off in flight)
    ('land',)                        MAV_CMD_NAV_LAND where it is

States, as published on /drone_<ID>/state:
    disarmed        nothing is sent
    armed           COMMAND_ARM: home captured; setpoints stream at home, 0.1 m up, so PX4 will
                    accept offboard. PX4 itself is not armed yet.
    mission         COMMAND_MISSION_START: 1 s more of that stream, offboard, 0.5 s, PX4 armed,
                    climb to takeoff_height over home (5 s, or until it is there), then the
                    GCS flies it for up to 15 min, then it lands. The GCS sends either
                    /control setpoints (position and yaw, streamed at 20 Hz) or /velocity
                    (sent on arrival, and at 20 Hz while fresh); the newer of the two counts.
                    If /velocity stops for velocity_timeout, the drone holds where it is.
    returning_home  COMMAND_RETURN_HOME: 5 s over home at takeoff_height, then it lands
    landing         PX4 land mode; disarm is sent and the state goes disarmed after 5 s
    killed          COMMAND_KILL: motors cut

Heights are local Up (positive up) except in the actions, which are NED (z_ned = -Up).
"""
from dataclasses import dataclass

DISARMED = 'disarmed'
ARMED = 'armed'
MISSION = 'mission'
RETURNING_HOME = 'returning_home'
LANDING = 'landing'
KILLED = 'killed'

PX4_MODE_STABILIZED = 0x00070000    # main mode 7 << 16: the RC transmitter flies
PX4_MODE_OFFBOARD = 0x00060000      # main mode 6 << 16: the GCS flies

# Mission phases
PRESTREAM = 'prestream'
OFFBOARD = 'offboard'
CLIMB = 'climb'
FOLLOW = 'follow'


@dataclass
class FlightParams:
    takeoff_height: float = 1.5     # m local Up, absolute (MISSION_TAKEOFF_ALT_M)
    ground_height: float = 0.1      # m local Up streamed before take-off
    prestream_time: float = 1.0     # s of setpoints before offboard is requested
    offboard_time: float = 0.5      # s of setpoints in offboard before arming
    climb_time: float = 5.0         # s to reach takeoff_height (MISSION_TAKEOFF_WAIT_MS) at most
    climb_tolerance: float = 0.15   # m below takeoff_height that counts as there: the climb ends
    velocity_timeout: float = 0.3   # s: an older /velocity is stale, and the drone holds where it is
    max_mission_time: float = 900.0     # s following setpoints before it lands by itself
    return_time: float = 5.0        # s over home before landing on COMMAND_RETURN_HOME
    land_time: float = 5.0          # s from the land command to disarm (MISSION_LAND_DESCEND_MS)


class FlightLogic:

    def __init__(self, params=None, log=None):
        self.p = params or FlightParams()
        self.log = log or (lambda level, text: None)
        self.state = DISARMED
        self.phase = None
        self.phase_start = 0.0
        self.home = (0.0, 0.0)              # N, E captured on COMMAND_ARM
        self.position = None                # latest PX4 local position (N, E, Up)
        self.yaw = None                     # latest PX4 yaw (rad, clockwise from North)
        self.setpoint = None                # latest /control setpoint (N, E, Up, yaw)
        self.setpoint_time = None
        self.velocity_cmd = None            # latest /velocity (vN, vE, vUp, yaw_rate)
        self.velocity_time = None
        self.gcs_control = False            # CONFIG_SOURCE_GCS

    # GCS inputs

    def command(self, text, now):
        """One /gcs/<drone>/command string. Returns the actions to send."""
        cmd = text.strip()
        if cmd == 'COMMAND_ARM':
            # Not while flying: a late or repeated ARM would pull a flying drone down to home.
            if self.state not in (DISARMED, ARMED, KILLED):
                self.log('warn', f'COMMAND_ARM ignored in state {self.state}')
                return []
            if self.position is not None:
                self.home = self.position[:2]
                self.log('info', 'home captured at N %.2f E %.2f (Up %.2f)' % self.position)
            else:
                self.log('warn', 'COMMAND_ARM before any PX4 position: home stays at '
                                 'N %.2f E %.2f' % self.home)
            self._enter(ARMED, now)
            return []

        if cmd == 'COMMAND_DISARM':
            self._enter(DISARMED, now)
            return [('arm', False)]

        if cmd == 'COMMAND_MISSION_START':
            if self.state not in (ARMED, RETURNING_HOME):
                self.log('warn', f'mission blocked in state {self.state}')
                return []
            self.setpoint = self.velocity_cmd = None    # nothing carried over from an earlier mission
            self.setpoint_time = self.velocity_time = None
            self._enter(MISSION, now, PRESTREAM)
            return []

        if cmd == 'COMMAND_RETURN_HOME':
            if self.state not in (MISSION, RETURNING_HOME):
                self.log('warn', f'return home blocked in state {self.state}: not flying')
                return []
            self._enter(RETURNING_HOME, now)
            return [('mode', PX4_MODE_OFFBOARD)]

        if cmd == 'COMMAND_ELAND':
            return self.eland(now)

        if cmd == 'COMMAND_KILL':
            self._enter(KILLED, now)
            return [('kill',)]

        self.log('warn', f'unknown command {cmd!r}')
        return []

    def config(self, text, now):
        """One /gcs/<drone>/config string. Returns the actions to send."""
        cfg = text.strip()
        if cfg == 'CONFIG_SOURCE_RC':
            self.gcs_control = False
            return [('mode', PX4_MODE_STABILIZED)]
        if cfg == 'CONFIG_SOURCE_GCS':
            self.gcs_control = True
            return [('mode', PX4_MODE_OFFBOARD)]
        self.log('warn', f'unknown config {cfg!r}')
        return []

    def control(self, north, east, up, yaw, now):
        """One /gcs/<drone>/control setpoint. Used at the next tick, or sent at once when the
        GCS has control (CONFIG_SOURCE_GCS) and the drone is armed."""
        self.setpoint = (north, east, up, yaw)
        self.setpoint_time = now
        if self.gcs_control and self.state == ARMED:
            return [('setpoint', north, east, -up, None)]
        return []

    def velocity(self, v_north, v_east, v_up, yaw_rate, now):
        """One /gcs/<drone>/velocity command: sent at once while the GCS flies the drone (after
        the climb). Ignored before that, and in any other state."""
        self.velocity_cmd = (v_north, v_east, v_up, yaw_rate)
        self.velocity_time = now
        if self.state == MISSION and self.phase == FOLLOW:
            return [('velocity', v_north, v_east, -v_up, yaw_rate)]
        return []

    def eland(self, now):
        """Land where it is: COMMAND_ELAND, or the link to the drone lost."""
        self._enter(LANDING, now)
        return [('land',)]

    def link_lost(self, now):
        """No telemetry from the drone for the link timeout. Like the C6's watchdog: land,
        unless it is on the ground or already landing. (The relay on the drone lands it too.)"""
        if self.state in (DISARMED, KILLED, LANDING):
            return []
        self.log('error', f'link to the drone lost in state {self.state}: landing')
        return self.eland(now)

    # 20 Hz

    def tick(self, now):
        """Called at 20 Hz. Returns the actions to send."""
        t = now - self.phase_start
        home_n, home_e = self.home
        ground = ('setpoint', home_n, home_e, -self.p.ground_height, None)
        cruise = ('setpoint', home_n, home_e, -self.p.takeoff_height, None)

        if self.state == ARMED:
            return [ground]

        if self.state == MISSION:
            if self.phase == PRESTREAM:
                if t < self.p.prestream_time:
                    return [ground]
                self._phase(OFFBOARD, now)
                return [('mode', PX4_MODE_OFFBOARD), ground]
            if self.phase == OFFBOARD:
                if t < self.p.offboard_time:
                    return [ground]
                self._phase(CLIMB, now)
                return [('arm', True), cruise]
            if self.phase == CLIMB:
                there = (self.position is not None
                         and self.position[2] >= self.p.takeoff_height - self.p.climb_tolerance)
                if t < self.p.climb_time and not there:
                    return [cruise]
                self._phase(FOLLOW, now)
                t = 0.0
            if t >= self.p.max_mission_time:
                self.log('warn', f'mission over {self.p.max_mission_time:.0f} s: landing')
                return self.eland(now)
            if self._velocity_is_newest():
                if now - self.velocity_time <= self.p.velocity_timeout:
                    v_north, v_east, v_up, yaw_rate = self.velocity_cmd
                    return [('velocity', v_north, v_east, -v_up, yaw_rate)]
                if self.position is None:
                    return [('velocity', 0.0, 0.0, 0.0, 0.0)]       # brake; hold once it is known
                # The velocity commands stopped: hold where it is.
                self.setpoint = (*self.position, self.yaw)
                self.setpoint_time = now
                self.log('warn', 'velocity commands stopped: holding at N %.2f E %.2f Up %.2f'
                         % self.position)
            if self.setpoint is None:
                return [('setpoint', home_n, home_e, -self.p.takeoff_height, 0.0)]
            north, east, up, yaw = self.setpoint
            return [('setpoint', north, east, -up, yaw)]

        if self.state == RETURNING_HOME:
            if t < self.p.return_time:
                return [cruise]
            return self.eland(now)

        if self.state == LANDING and t >= self.p.land_time:
            self._enter(DISARMED, now)
            return [('arm', False)]

        return []

    def _velocity_is_newest(self):
        if self.velocity_time is None:
            return False
        return self.setpoint_time is None or self.velocity_time > self.setpoint_time

    def _enter(self, state, now, phase=None):
        if state != self.state:
            self.log('info', f'state {self.state} -> {state}')
        self.state = state
        self._phase(phase, now)

    def _phase(self, phase, now):
        self.phase = phase
        self.phase_start = now
