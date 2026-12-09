"""Relay tests. Run from child/pi: python3 -m pytest tests

The MAVLink cross-checks and the end-to-end test need pymavlink and pyserial
(python3 -m pip install pymavlink pyserial); without them they are skipped.
"""
import os
import socket
import struct
import sys
import threading
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import opossum_mavlink as relay_mod  # noqa: E402
from opossum_mavlink import (COMMAND_LONG, HEARTBEAT, MAV_CMD_NAV_LAND, SET_POSITION_TARGET_LOCAL_NED,  # noqa: E402
                             SYSTEM_TIME, TIMESYNC,
                             GcsClock, Packer, Relay, crc_ok, decode, frame_header, split_frames)

os.environ.setdefault('MAVLINK20', '1')
os.environ.setdefault('MAVLINK_DIALECT', 'common')
try:
    from pymavlink import mavutil
    from pymavlink.dialects.v20 import common as mavlink2
except ImportError:
    mavutil = mavlink2 = None
needs_pymavlink = pytest.mark.skipif(mavlink2 is None, reason='needs pymavlink')

PX4_OFFBOARD = 6 << 16
PX4_POSCTL = 3 << 16
PX4_AUTO_LAND = (4 << 16) | (6 << 24)
PX4_AUTO_LOITER = (4 << 16) | (3 << 24)
SECOND = 1_000_000_000


class FakeSerial:
    def __init__(self):
        self.written = []

    def write(self, data):
        self.written.append(bytes(data))

    def frames(self):
        return split_frames(bytearray(b''.join(self.written)))


class FakeSocket:
    def __init__(self):
        self.sent = []

    def sendto(self, data, addr):
        self.sent.append((bytes(data), addr))


def px4_frame(packer, msgid, *fields):
    return packer.pack(msgid, *fields)


def heartbeat(custom_mode, armed):
    # type quadrotor (2), autopilot PX4 (12), base_mode custom (1) | armed (128)
    return Packer(1, 1).pack(HEARTBEAT, custom_mode, 2, 12, 1 | (128 if armed else 0), 4, 3)


def make_relay(**kw):
    return Relay(FakeSerial(), FakeSocket(), ('10.0.0.1', 14550), **kw)


# MAVLink framing and packing

@needs_pymavlink
def test_crc_extras_match_pymavlink():
    for msgid, extra in relay_mod.CRC_EXTRA.items():
        assert mavlink2.mavlink_map[msgid].crc_extra == extra


@needs_pymavlink
def test_packed_frames_parse_in_pymavlink():
    packer = Packer(42, 200)
    parser = mavlink2.MAVLink(None)
    nan = float('nan')
    frames = [
        packer.pack(HEARTBEAT, 0, 18, 8, 0, 4, 3),
        packer.pack(SYSTEM_TIME, 1_765_000_000_123_456, 789),
        packer.pack(TIMESYNC, 123_456_789_000, -55, 1, 1),
        packer.pack(COMMAND_LONG, 0.0, 0.0, 0.0, 0.0, nan, nan, nan, MAV_CMD_NAV_LAND, 1, 1, 0),
    ]
    msgs = parser.parse_buffer(b''.join(frames))
    assert [m.get_type() for m in msgs] == ['HEARTBEAT', 'SYSTEM_TIME', 'TIMESYNC', 'COMMAND_LONG']
    assert all(m.get_srcSystem() == 42 and m.get_srcComponent() == 200 for m in msgs)
    assert [m.get_seq() for m in msgs] == [0, 1, 2, 3]
    assert msgs[1].time_unix_usec == 1_765_000_000_123_456 and msgs[1].time_boot_ms == 789
    # pymavlink's (ArduPilot's) TIMESYNC lacks the target extension fields PX4 has; check them here
    assert (msgs[2].tc1, msgs[2].ts1) == (123_456_789_000, -55)
    assert decode(TIMESYNC, frame_header(frames[2])[3]) == (123_456_789_000, -55, 1, 1)
    land = msgs[3]
    assert land.command == MAV_CMD_NAV_LAND and (land.target_system, land.target_component) == (1, 1)
    assert land.param1 == 0.0 and land.param7 != land.param7   # NaN


@needs_pymavlink
def test_pymavlink_frames_decode_here():
    mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
    hb = mav.heartbeat_encode(2, 12, 129, PX4_OFFBOARD, 4).pack(mav)
    ts = mav.timesync_encode(0, 987654321).pack(mav)             # no target fields: zero-filled
    st = mav.system_time_encode(1_700_000_000_000_000, 5).pack(mav)
    for raw, msgid in ((hb, HEARTBEAT), (ts, TIMESYNC), (st, SYSTEM_TIME)):
        (frame,) = split_frames(bytearray(raw))
        assert crc_ok(frame) and frame_header(frame)[0] == msgid
    assert decode(HEARTBEAT, frame_header(split_frames(bytearray(hb))[0])[3])[:4] == (PX4_OFFBOARD, 2, 12, 129)
    assert decode(TIMESYNC, frame_header(split_frames(bytearray(ts))[0])[3]) == (0, 987654321, 0, 0)

    sp = mav.set_position_target_local_ned_encode(0, 1, 1, 1, 0xFF8, 1, 2, -3, 0, 0, 0, 0, 0, 0, 0, 0).pack(mav)
    (frame,) = split_frames(bytearray(sp))
    assert frame_header(frame)[0] == 84 and crc_ok(frame)


@needs_pymavlink
def test_stopped_setpoint_matches_pymavlink():
    mav = mavlink2.MAVLink(None, srcSystem=42, srcComponent=200)
    sent = mav.set_position_target_local_ned_encode(
        1234, 1, 1, 1, 0x5C7, 0, 0, 0, 1.5, -0.5, 0.25, 0, 0, 0, 0, 0.4).pack(mav)
    (frame,) = split_frames(bytearray(sent))
    fields = decode(SET_POSITION_TARGET_LOCAL_NED, frame_header(frame)[3])
    assert fields[0] == 1234 and fields[4:7] == (1.5, -0.5, 0.25) and fields[12:] == (0x5C7, 1, 1, 1)
    assert fields[11] == pytest.approx(0.4)
    (held,) = mavlink2.MAVLink(None).parse_buffer(relay_mod.stopped_setpoint(frame, Packer(42, 200)))
    assert (held.vx, held.vy, held.vz, held.yaw_rate) == (0, 0, 0, 0)
    assert (held.type_mask, held.time_boot_ms, held.target_system) == (0x5C7, 1234, 1)

    position = mav.set_position_target_local_ned_encode(0, 1, 1, 1, 0xFF8, 1, 2, -3, 0, 0, 0, 0, 0, 0, 0, 0).pack(mav)
    (frame,) = split_frames(bytearray(position))
    assert relay_mod.stopped_setpoint(frame, Packer(42, 200)) is frame     # repeated as it is


def test_split_frames_skips_junk_and_keeps_partial_frames():
    a = Packer(1, 1).pack(SYSTEM_TIME, 5, 6)
    b = Packer(1, 1).pack(TIMESYNC, 0, 7, 1, 1)
    buf = bytearray(b'\x00\x13junk' + a + b[:5])
    assert split_frames(buf) == [a]
    assert buf == b[:5]
    buf += b[5:]
    assert split_frames(buf) == [b]
    assert buf == b''


def test_split_frames_mavlink1_and_signed():
    v1 = bytes([0xFE, 2, 0, 1, 1, 0, 9, 9, 0xAA, 0xBB])                 # 8 + 2 bytes
    signed = bytes([0xFD, 1, 0x01, 0, 0, 1, 1, 0, 0, 0, 7, 1, 2]) + bytes(13)
    buf = bytearray(v1 + signed)
    assert split_frames(buf) == [v1, signed]


def test_crc_rejects_corruption():
    frame = bytearray(Packer(1, 1).pack(HEARTBEAT, 0, 2, 12, 129, 4, 3))
    assert crc_ok(bytes(frame))
    frame[12] ^= 0x01
    assert not crc_ok(bytes(frame))


def test_gcs_clock_takes_the_fastest_sample():
    clock = GcsClock(window_s=10.0)
    assert clock.now_ns(0) is None
    # GCS clock = local + 1000 s; one-way delays 9, 3 and 20 ms
    for arrival_ms, delay_ms in ((100, 9), (200, 3), (300, 20)):
        local = arrival_ms * 1_000_000
        clock.add((local - delay_ms * 1_000_000 + 1000 * SECOND) // 1000, local)
    assert clock.now_ns(SECOND) == pytest.approx(SECOND + 1000 * SECOND - 3_000_000)


# Relay behaviour

def test_px4_heartbeat_sets_armed_and_mode():
    r = make_relay()
    assert r.from_px4(heartbeat(PX4_OFFBOARD, True), 0)
    assert r.armed and r.custom_mode == PX4_OFFBOARD and r.px4 == (1, 1)


def test_timesync_answered_in_gcs_time_and_not_forwarded():
    r = make_relay()
    request = Packer(1, 1).pack(TIMESYNC, 0, 555, 0, 0)
    assert r.from_px4(request, 0) is False                  # no GCS clock yet: dropped, unanswered
    assert r.ser.written == []

    now = time.monotonic_ns()
    r.from_gcs(Packer(42, 200).pack(SYSTEM_TIME, int(time.time() * 1e6), 0), now)
    assert r.from_px4(request, now) is False
    (reply,) = r.ser.frames()
    msgid, sysid, compid, payload = frame_header(reply)
    tc1, ts1, target_system, target_component = decode(TIMESYNC, payload)
    assert (msgid, sysid, compid) == (TIMESYNC, 42, 200)
    assert ts1 == 555 and (target_system, target_component) == (1, 1)
    assert abs(tc1 - time.time_ns()) < 50_000_000            # the GCS's clock, within 50 ms

    reply_to_other = Packer(1, 1).pack(TIMESYNC, 99, 555, 1, 1)
    assert r.from_px4(reply_to_other, now) is True           # not a request: passes through


def flying_relay(mode=PX4_OFFBOARD, armed=True):
    r = make_relay(link_timeout=2.0)
    r.from_px4(heartbeat(mode, armed), 0)
    setpoint = mavlink_setpoint()
    r.from_gcs(setpoint, 0)
    return r, setpoint


def mavlink_setpoint():
    # A SET_POSITION_TARGET_LOCAL_NED frame; only its id matters to the relay.
    payload = struct.pack('<I11fHBBB', 0, 1, 2, -1.5, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF8, 1, 1, 1)
    header = bytes((0xFD, len(payload), 0, 0, 0, 42, 200, 84, 0, 0))
    return header + payload + b'\x00\x00'


def test_short_dropout_repeats_the_last_setpoint():
    r, setpoint = flying_relay()
    r.watchdog_step(SECOND // 10)                           # 0.1 s: normal jitter
    assert r.ser.written == []
    for ms in range(250, 2000, 50):
        r.watchdog_step(ms * 1_000_000)
    assert len(r.ser.written) == 35 and set(r.ser.written) == {setpoint}


def test_dropout_stops_a_velocity_setpoint():
    # Velocity and yaw rate (the teleop's sticks): repeated at zero velocity, so the drone
    # brakes and hovers instead of flying on.
    r = make_relay(link_timeout=2.0)
    r.from_px4(heartbeat(PX4_OFFBOARD, True), 0)
    payload = struct.pack('<I11fHBBB', 7, 0, 0, 0, 1.0, -0.5, 0.2, 0, 0, 0, 0, 0.3, 0x5C7, 1, 1, 1)
    sent = Packer(42, 200).pack(SET_POSITION_TARGET_LOCAL_NED, *struct.unpack('<I11fHBBB', payload))
    r.from_gcs(sent, 0)
    for ms in range(250, 500, 50):
        r.watchdog_step(ms * 1_000_000)
    held = r.ser.frames()
    assert len(held) == 5 and all(crc_ok(f) for f in held)
    fields = decode(SET_POSITION_TARGET_LOCAL_NED, frame_header(held[0])[3])
    assert fields[0] == 7 and fields[12] == 0x5C7                # same time and type_mask
    assert fields[4:7] == (0.0, 0.0, 0.0) and fields[11] == 0.0  # stopped


def test_link_loss_lands_once_per_second():
    r, setpoint = flying_relay()
    for ms in range(2000, 3600, 50):
        r.watchdog_step(ms * 1_000_000)
    lands = [f for f in r.ser.frames() if frame_header(f)[0] == COMMAND_LONG]
    assert len(lands) == 2                                  # at 2.0 s and 3.0 s
    fields = decode(COMMAND_LONG, frame_header(lands[0])[3])
    assert fields[7:10] == (MAV_CMD_NAV_LAND, 1, 1)


@pytest.mark.parametrize('mode', [PX4_POSCTL, PX4_AUTO_LAND])
def test_no_landing_when_a_pilot_flies_or_it_is_landing(mode):
    r, _ = flying_relay(mode)
    r.watchdog_step(3 * SECOND)
    assert all(frame_header(f)[0] != COMMAND_LONG for f in r.ser.frames())


def test_hold_mode_lands_and_disarmed_does_not():
    r, _ = flying_relay(PX4_AUTO_LOITER)
    r.watchdog_step(3 * SECOND)
    assert any(frame_header(f)[0] == COMMAND_LONG for f in r.ser.frames())
    r, _ = flying_relay(PX4_OFFBOARD, armed=False)
    r.watchdog_step(3 * SECOND)
    assert all(frame_header(f)[0] != COMMAND_LONG for f in r.ser.frames())


def test_no_failsafe_option_and_no_gcs_ever():
    r, _ = flying_relay()
    r.failsafe = False
    r.watchdog_step(3 * SECOND)
    assert all(frame_header(f)[0] != COMMAND_LONG for f in r.ser.frames())
    r = make_relay()
    r.from_px4(heartbeat(PX4_OFFBOARD, True), 0)
    r.watchdog_step(10 * SECOND)
    assert r.ser.written == []


def test_heartbeats_only_do_not_trigger_the_hold():
    r = make_relay()
    r.from_gcs(Packer(42, 200).pack(HEARTBEAT, 0, 18, 8, 0, 4, 3), 0)
    r.watchdog_step(SECOND)
    assert r.ser.written == []


# End to end: PX4 on a pseudo-terminal, the real relay threads, pymavlink as the GCS

@needs_pymavlink
def test_end_to_end_over_a_pty():
    serial = pytest.importorskip('serial')
    import pty
    master, slave = pty.openpty()
    ser = serial.Serial(os.ttyname(slave), 115200, timeout=0.005, write_timeout=0.5)

    gcs = mavutil.mavlink_connection('udpin:127.0.0.1:0', source_system=42, source_component=200)
    gcs_port = gcs.port.getsockname()[1]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    sock.settimeout(0.1)
    relay = Relay(ser, sock, ('127.0.0.1', gcs_port), link_timeout=0.6)

    def watchdog_loop():                    # what main() does
        while relay.running:
            relay.watchdog_step(time.monotonic_ns())
            time.sleep(0.05)

    threads = [threading.Thread(target=loop, daemon=True)
               for loop in (relay.serial_loop, relay.udp_loop, watchdog_loop)]
    for t in threads:
        t.start()

    px4 = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
    px4_rx = mavlink2.MAVLink(None)
    px4_rx.robust_parsing = True

    def px4_send(msg):
        os.write(master, msg.pack(px4))

    def px4_read(seconds):
        """Messages the relay wrote to PX4 within `seconds`."""
        msgs, end = [], time.monotonic() + seconds
        os.set_blocking(master, False)
        while time.monotonic() < end:
            try:
                msgs += [m for m in px4_rx.parse_buffer(os.read(master, 4096)) or [] if m]
            except BlockingIOError:
                time.sleep(0.005)
        return msgs

    try:
        # PX4 -> GCS
        px4_send(px4.heartbeat_encode(2, 12, 129, PX4_OFFBOARD, 4))
        px4_send(px4.local_position_ned_encode(1000, 1.0, 2.0, -3.0, 0.1, 0.2, 0.3))
        got = [gcs.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=2)]
        assert got[0] is not None and (got[0].x, got[0].z) == (1.0, -3.0)

        # GCS -> PX4, and the GCS clock for TIMESYNC
        gcs.mav.system_time_send(int(time.time() * 1e6), 0)
        gcs.mav.set_position_target_local_ned_send(0, 1, 1, 1, 0xFF8, 4.0, 5.0, -1.5, 0, 0, 0, 0, 0, 0, 0, 0)
        msgs = px4_read(0.1)            # before the hold starts (0.2 s)
        assert sorted(m.get_type() for m in msgs) == ['SET_POSITION_TARGET_LOCAL_NED', 'SYSTEM_TIME']

        sent = time.time_ns()
        px4_send(px4.timesync_encode(0, sent))
        msgs = px4_read(1.4)            # the GCS stays quiet from here on
        replies = [m for m in msgs if m.get_type() == 'TIMESYNC']
        assert len(replies) == 1 and replies[0].ts1 == sent
        assert abs(replies[0].tc1 - sent) < 50_000_000     # the GCS clock when it answered
        assert gcs.recv_match(type='TIMESYNC', blocking=False) is None   # not forwarded

        # GCS quiet: its setpoint repeated at 20 Hz from 0.2 s, then a land command at 0.6 s
        kinds = [m.get_type() for m in msgs if m.get_type() != 'TIMESYNC']
        first_land = kinds.index('COMMAND_LONG')
        assert 5 <= first_land <= 9 and set(kinds[:first_land]) == {'SET_POSITION_TARGET_LOCAL_NED'}
        held = [m for m in msgs if m.get_type() == 'SET_POSITION_TARGET_LOCAL_NED']
        assert all((m.x, m.y, m.z) == (4.0, 5.0, -1.5) for m in held)
        lands = [m for m in msgs if m.get_type() == 'COMMAND_LONG']
        assert all(m.command == MAV_CMD_NAV_LAND for m in lands)
        assert 'SET_POSITION_TARGET_LOCAL_NED' not in kinds[first_land:]      # no holding after
    finally:
        relay.running = False
        for t in threads:
            t.join(timeout=1)
        ser.close()
        os.close(master)
        sock.close()
        gcs.close()


def test_watchdog_runs_without_gcs_or_px4():
    r = make_relay()
    r.watchdog_step(100 * SECOND)
    assert 'no PX4 yet' in r.status(100 * SECOND, 5.0)
