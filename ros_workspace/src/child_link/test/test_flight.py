"""Flight logic tests: the C6 firmware's behaviour, step by step. No ROS needed:
python3 -m pytest test (from the package folder)."""

import pytest

from child_link.flight import (ARMED, DISARMED, KILLED, LANDING, MISSION, PX4_MODE_OFFBOARD,
                               PX4_MODE_STABILIZED, RETURNING_HOME, FlightLogic)

DT = 0.05   # the node ticks at 20 Hz


def run(logic, start, seconds):
    """Ticks from start for `seconds`; returns (end time, every action sent)."""
    actions = []
    t = start
    for _ in range(round(seconds / DT)):
        t += DT
        actions += logic.tick(t)
    return t, actions


def kinds(actions):
    return [a[0] for a in actions]


def armed_logic(position=(2.0, -1.0, 0.2)):
    logic = FlightLogic()
    logic.position = position
    assert logic.command('COMMAND_ARM', 0.0) == []
    return logic


def test_arm_captures_home_and_streams_ground_setpoints():
    logic = armed_logic()
    assert logic.state == ARMED
    assert logic.home == (2.0, -1.0)
    _, actions = run(logic, 0.0, 0.5)
    assert actions == [('setpoint', 2.0, -1.0, -0.1, None)] * 10   # 0.1 m up, no arming yet


def test_mission_take_off_sequence():
    logic = armed_logic()
    assert logic.command(' COMMAND_MISSION_START\n', 0.0) == []
    assert logic.state == MISSION

    t, actions = run(logic, 0.0, 0.95)                    # 1 s of ground setpoints
    assert set(kinds(actions)) == {'setpoint'}
    assert all(a[3] == pytest.approx(-0.1) for a in actions)

    t, actions = run(logic, t, 0.1)                       # then offboard
    assert ('mode', PX4_MODE_OFFBOARD) in actions
    t, actions = run(logic, t, 0.5)                       # 0.5 s later, arm and climb
    assert ('arm', True) in actions
    climb = actions[kinds(actions).index('arm') + 1:]
    assert all(a == ('setpoint', 2.0, -1.0, -1.5, None) for a in climb)

    t, actions = run(logic, t, 4.9)                       # 5 s climb, still no yaw
    assert set(a[4] for a in actions) == {None}
    t, actions = run(logic, t, 0.2)                       # then hold over home with yaw 0
    assert actions[-1] == ('setpoint', 2.0, -1.0, -1.5, 0.0)

    logic.control(3.0, 4.0, 1.2, 0.5, t)                  # and follow /control
    _, actions = run(logic, t, 0.05)
    assert actions == [('setpoint', 3.0, 4.0, -1.2, 0.5)]


def test_mission_lands_after_max_time():
    logic = armed_logic()
    logic.p.max_mission_time = 2.0
    logic.command('COMMAND_MISSION_START', 0.0)
    t, actions = run(logic, 0.0, 6.5 + 2.1)
    assert ('land',) in actions
    assert logic.state == LANDING
    t, actions = run(logic, t, 5.1)
    assert ('arm', False) in actions
    assert logic.state == DISARMED


def test_mission_only_from_armed_or_returning():
    logic = FlightLogic()
    assert logic.command('COMMAND_MISSION_START', 0.0) == []
    assert logic.state == DISARMED


def test_mission_start_clears_the_old_setpoint():
    logic = armed_logic()
    logic.control(9.0, 9.0, 3.0, 1.0, 0.0)
    logic.command('COMMAND_MISSION_START', 0.0)
    _, actions = run(logic, 0.0, 7.0)
    assert actions[-1] == ('setpoint', 2.0, -1.0, -1.5, 0.0)


def test_return_home_hovers_then_lands():
    logic = armed_logic()
    logic.command('COMMAND_MISSION_START', 0.0)
    t, _ = run(logic, 0.0, 8.0)
    actions = logic.command('COMMAND_RETURN_HOME', t)
    assert actions == [('mode', PX4_MODE_OFFBOARD)]
    assert logic.state == RETURNING_HOME
    t, actions = run(logic, t, 4.9)
    assert set(actions) == {('setpoint', 2.0, -1.0, -1.5, None)}
    t, actions = run(logic, t, 0.2)
    assert ('land',) in actions and logic.state == LANDING


def test_return_home_needs_a_flight():
    logic = armed_logic()
    assert logic.command('COMMAND_RETURN_HOME', 0.0) == []
    assert logic.state == ARMED


def test_eland_disarms_after_land_time():
    logic = armed_logic()
    assert logic.command('COMMAND_ELAND', 0.0) == [('land',)]
    assert logic.state == LANDING
    t, actions = run(logic, 0.0, 4.9)
    assert actions == []
    _, actions = run(logic, t, 0.2)
    assert actions == [('arm', False)]
    assert logic.state == DISARMED


def test_kill_stops_everything():
    logic = armed_logic()
    logic.command('COMMAND_MISSION_START', 0.0)
    run(logic, 0.0, 3.0)
    assert logic.command('COMMAND_KILL', 3.0) == [('kill',)]
    assert logic.state == KILLED
    _, actions = run(logic, 3.0, 10.0)
    assert actions == []


def test_arm_is_ignored_in_flight():
    logic = armed_logic()
    logic.command('COMMAND_MISSION_START', 0.0)
    run(logic, 0.0, 8.0)
    assert logic.command('COMMAND_ARM', 8.0) == []
    assert logic.state == MISSION


def test_arm_again_after_kill():
    logic = armed_logic()
    logic.command('COMMAND_KILL', 0.0)
    logic.command('COMMAND_ARM', 1.0)
    assert logic.state == ARMED


def test_disarm_from_any_state():
    logic = armed_logic()
    logic.command('COMMAND_MISSION_START', 0.0)
    assert logic.command('COMMAND_DISARM', 1.0) == [('arm', False)]
    assert logic.state == DISARMED


def test_config_source():
    logic = FlightLogic()
    assert logic.config('CONFIG_SOURCE_RC', 0.0) == [('mode', PX4_MODE_STABILIZED)]
    assert logic.config('CONFIG_SOURCE_GCS', 0.0) == [('mode', PX4_MODE_OFFBOARD)]
    assert logic.config('CONFIG_NOPE', 0.0) == []


def test_control_goes_straight_out_when_gcs_controls_an_armed_drone():
    logic = armed_logic()
    assert logic.control(1.0, 2.0, 0.5, 0.0, 0.0) == []
    logic.config('CONFIG_SOURCE_GCS', 0.0)
    assert logic.control(1.0, 2.0, 0.5, 0.0, 0.0) == [('setpoint', 1.0, 2.0, -0.5, None)]


def test_link_lost_lands_unless_on_the_ground():
    logic = FlightLogic()
    assert logic.link_lost(0.0) == []                     # disarmed: nothing to do
    logic = armed_logic()
    logic.command('COMMAND_MISSION_START', 0.0)
    run(logic, 0.0, 8.0)
    assert logic.link_lost(8.0) == [('land',)]
    assert logic.state == LANDING
    assert logic.link_lost(8.5) == []                     # already landing


def test_unknown_command_is_logged():
    logged = []
    logic = FlightLogic(log=lambda level, text: logged.append((level, text)))
    assert logic.command('COMMAND_FLIP', 0.0) == []
    assert logged and logged[-1][0] == 'warn'


def following_logic():
    """A mission past its climb: the GCS flies the drone."""
    logic = armed_logic()
    logic.command('COMMAND_MISSION_START', 0.0)
    t, _ = run(logic, 0.0, 7.0)
    logic.position = (2.0, -1.0, 1.5)
    logic.yaw = 0.25
    return logic, t


def test_climb_ends_once_the_drone_is_there():
    logic = armed_logic()
    logic.command('COMMAND_MISSION_START', 0.0)
    t, _ = run(logic, 0.0, 2.0)                           # armed, climbing
    logic.velocity(1.0, 0.0, 0.0, 0.0, t)
    assert logic.tick(t)[0] == ('setpoint', 2.0, -1.0, -1.5, None)    # still climbing: ignored
    logic.position = (2.0, -1.0, 1.36)                    # within climb_tolerance of 1.5 m
    assert logic.velocity(1.0, 0.0, 0.0, 0.0, t) == []    # the climb ends at the next tick
    assert logic.tick(t + DT) == [('velocity', 1.0, 0.0, -0.0, 0.0)]


def test_velocity_goes_out_at_once_and_streams_while_fresh():
    logic, t = following_logic()
    assert logic.velocity(0.5, -0.2, 0.3, 0.1, t) == [('velocity', 0.5, -0.2, -0.3, 0.1)]
    _, actions = run(logic, t, 0.25)                      # fresh for velocity_timeout (0.3 s)
    assert actions == [('velocity', 0.5, -0.2, -0.3, 0.1)] * 5


def test_stale_velocity_holds_where_the_drone_is():
    logic, t = following_logic()
    logic.velocity(1.0, 0.0, 0.0, 0.0, t)
    logic.position = (3.1, -0.9, 1.6)                     # where it got to
    _, actions = run(logic, t, 0.5)
    assert actions[-1] == ('setpoint', 3.1, -0.9, -1.6, 0.25)   # held there, heading kept
    assert ('setpoint', 2.0, -1.0, -1.5, 0.0) not in actions    # never pulled back home


def test_the_newer_of_control_and_velocity_counts():
    logic, t = following_logic()
    logic.velocity(1.0, 0.0, 0.0, 0.0, t)
    logic.control(4.0, 1.0, 2.0, 0.5, t + 0.1)            # e.g. the teleop's hold
    assert logic.tick(t + 0.15) == [('setpoint', 4.0, 1.0, -2.0, 0.5)]
    logic.velocity(0.0, 1.0, 0.0, 0.0, t + 0.2)
    assert logic.tick(t + 0.25) == [('velocity', 0.0, 1.0, -0.0, 0.0)]


def test_velocity_is_ignored_unless_the_gcs_is_flying():
    logic = armed_logic()
    assert logic.velocity(1.0, 0.0, 0.0, 0.0, 0.1) == []
    assert logic.tick(0.15) == [('setpoint', 2.0, -1.0, -0.1, None)]   # armed: ground stream
    logic, t = following_logic()
    logic.velocity(1.0, 0.0, 0.0, 0.0, t)
    logic.command('COMMAND_ELAND', t)
    assert logic.velocity(1.0, 0.0, 0.0, 0.0, t) == []
    assert 'velocity' not in kinds(run(logic, t, 1.0)[1])


def test_mission_start_clears_an_old_velocity():
    logic, t = following_logic()
    logic.velocity(1.0, 0.0, 0.0, 0.0, t)
    logic.command('COMMAND_RETURN_HOME', t)
    logic.command('COMMAND_MISSION_START', t)
    assert logic.velocity_cmd is None and logic.velocity_time is None
