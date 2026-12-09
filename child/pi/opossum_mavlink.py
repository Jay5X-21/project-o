#!/usr/bin/env python3
"""MAVLink relay between PX4 (serial) and child_link on the GCS (UDP), for the child's Pi.

It replaces the ESP32-C6 firmware's link to PX4. The flight logic the C6 ran (arming,
take-off, setpoint stream, return home, landing) now runs on the GCS in child_link
(ros_workspace/src/child_link). This program carries child_link's MAVLink to PX4's TELEM
port and PX4's telemetry back. It keeps two jobs on the drone, because they must work
when Wi-Fi does not:

Link-loss failsafe
    If the GCS goes quiet while it was streaming setpoints, the last setpoint is repeated
    at 20 Hz (a velocity setpoint at zero velocity: the drone brakes and hovers), so a short
    Wi-Fi dropout does not throw PX4 out of offboard. If the GCS is
    still quiet after --link-timeout (2 s, like the C6's watchdog), PX4 is told to land
    (MAV_CMD_NAV_LAND). It is not told if a pilot is flying it in a manual mode, or if it
    is already landing or returning.

Time sync
    PX4 ignores TIMESYNC replies that take more than 10 ms to come back, which a Wi-Fi
    round trip often does. The relay answers PX4's TIMESYNC requests itself, in the GCS's
    clock (estimated from the SYSTEM_TIME messages child_link sends). The capture stamps
    child_link puts on VISION_POSITION_ESTIMATE then become the right PX4 times.

Everything else passes through unchanged. Only the configured GCS address can talk to PX4.

    python3 opossum_mavlink.py --gcs 172.20.10.4                  # /dev/serial0 at 115200
    python3 opossum_mavlink.py --gcs 172.20.10.4 --baud 921600    # must match PX4's SER_TEL1_BAUD

Needs only python3-serial (no pymavlink): the few messages it reads or writes are packed here.
"""
import argparse
import collections
import logging
import os
import socket
import struct
import threading
import time

log = logging.getLogger('mavlink')

STX_V1 = 0xFE
STX_V2 = 0xFD
SIGNED = 0x01                       # MAVLink 2 incompat flag: 13-byte signature after the CRC

# Messages this relay reads or writes.
HEARTBEAT = 0
SYSTEM_TIME = 2
COMMAND_LONG = 76
SET_POSITION_TARGET_LOCAL_NED = 84
TIMESYNC = 111
CRC_EXTRA = {HEARTBEAT: 50, SYSTEM_TIME: 137, COMMAND_LONG: 152,
             SET_POSITION_TARGET_LOCAL_NED: 143, TIMESYNC: 34}
LAYOUT = {
    # custom_mode, type, autopilot, base_mode, system_status, mavlink_version
    HEARTBEAT: struct.Struct('<IBBBBB'),
    # time_unix_usec, time_boot_ms
    SYSTEM_TIME: struct.Struct('<QI'),
    # param1..7, command, target_system, target_component, confirmation
    COMMAND_LONG: struct.Struct('<7fHBBB'),
    # tc1, ts1, target_system, target_component
    TIMESYNC: struct.Struct('<qqBB'),
    # time_boot_ms, x, y, z, vx, vy, vz, afx, afy, afz, yaw, yaw_rate, type_mask,
    # target_system, target_component, coordinate_frame
    SET_POSITION_TARGET_LOCAL_NED: struct.Struct('<I11fHBBB'),
}

MAV_CMD_NAV_LAND = 21
IGNORE_VELOCITY = 0x038             # SET_POSITION_TARGET_LOCAL_NED type_mask: vx, vy, vz unused
IGNORE_YAW_RATE = 0x800             # ... yaw_rate unused
MAV_MODE_FLAG_SAFETY_ARMED = 0x80
MAV_AUTOPILOT_INVALID = 8

# PX4 custom_mode: main mode in bits 16-23, AUTO sub-mode in bits 24-31.
PX4_MAIN_MODES = {1: 'MANUAL', 2: 'ALTCTL', 3: 'POSCTL', 4: 'AUTO', 5: 'ACRO',
                  6: 'OFFBOARD', 7: 'STABILIZED', 8: 'RATTITUDE'}
PX4_AUTO_MODES = {1: 'READY', 2: 'TAKEOFF', 3: 'LOITER', 4: 'MISSION', 5: 'RTL',
                  6: 'LAND', 8: 'FOLLOW', 9: 'PRECLAND'}
PX4_PILOT_MODES = {1, 2, 3, 5, 7, 8}            # a pilot is flying: leave it alone
PX4_AUTO = 4
PX4_AUTO_GOING_DOWN = {5, 6, 9}                 # RTL, LAND, PRECLAND: already coming down

GCS_PORT = 14550
LOCAL_PORT = 14555

FLUSH_BYTES = 1024                  # send PX4's frames to the GCS once this many are waiting...
FLUSH_NS = 5_000_000                # ...or the oldest has waited 5 ms
HOLD_AFTER_NS = 200_000_000         # GCS quiet this long: start repeating its last setpoint
HOLD_PERIOD_NS = 50_000_000         # at 20 Hz, like the C6's setpoint stream
SETPOINT_FRESH_NS = 500_000_000     # only if a setpoint came this soon before the GCS went quiet
LAND_REPEAT_NS = 1_000_000_000      # resend the land command until PX4 is landing
STATUS_NS = 5_000_000_000
PX4_SILENT_NS = 5_000_000_000


def x25(data, crc=0xFFFF):
    """MAVLink's CRC-16/MCRF4XX, continued from crc."""
    for b in data:
        b ^= crc & 0xFF
        b = (b ^ (b << 4)) & 0xFF
        crc = (crc >> 8) ^ (b << 8) ^ (b << 3) ^ (b >> 4)
    return crc


def split_frames(buf):
    """Removes the complete MAVLink frames from the front of buf (a bytearray) and returns them.

    Bytes before a start byte are dropped. An incomplete frame stays in buf for the next call.
    Frames are cut by their length byte only: checksums are checked for the messages this
    relay acts on (crc_ok), and PX4 and pymavlink check everything else themselves.
    """
    frames = []
    i, n = 0, len(buf)
    while i < n:
        stx = buf[i]
        if stx == STX_V2:
            if n - i < 3:
                break
            length = 12 + buf[i + 1] + (13 if buf[i + 2] & SIGNED else 0)
        elif stx == STX_V1:
            if n - i < 2:
                break
            length = 8 + buf[i + 1]
        else:
            i += 1
            continue
        if n - i < length:
            break
        frames.append(bytes(buf[i:i + length]))
        i += length
    del buf[:i]
    return frames


def frame_header(frame):
    """(msgid, sysid, compid, payload) of one frame from split_frames."""
    if frame[0] == STX_V2:
        return frame[7] | frame[8] << 8 | frame[9] << 16, frame[5], frame[6], frame[10:10 + frame[1]]
    return frame[5], frame[3], frame[4], frame[6:6 + frame[1]]


def crc_ok(frame):
    """True if the frame is one of the messages in CRC_EXTRA and its checksum is right."""
    msgid = frame_header(frame)[0]
    extra = CRC_EXTRA.get(msgid)
    if extra is None:
        return False
    end = (10 if frame[0] == STX_V2 else 6) + frame[1]
    if len(frame) < end + 2:
        return False
    return x25(bytes([extra]), x25(frame[1:end])) == frame[end] | frame[end + 1] << 8


def decode(msgid, payload):
    """Fields of a payload. MAVLink 2 drops trailing zero bytes, so pad them back."""
    layout = LAYOUT[msgid]
    return layout.unpack(bytes(payload[:layout.size]).ljust(layout.size, b'\0'))


def stopped_setpoint(frame, packer):
    """The setpoint to repeat while the GCS is quiet. A position setpoint is repeated as it
    is: the drone holds there. A velocity setpoint would keep the drone moving, so it is
    repeated with its velocities and yaw rate zeroed: the drone brakes and hovers."""
    _, _, _, payload = frame_header(frame)
    fields = list(decode(SET_POSITION_TARGET_LOCAL_NED, payload))
    type_mask = fields[12]
    if type_mask & IGNORE_VELOCITY == IGNORE_VELOCITY and type_mask & IGNORE_YAW_RATE:
        return frame
    fields[4:7] = (0.0, 0.0, 0.0)
    fields[11] = 0.0
    return packer.pack(SET_POSITION_TARGET_LOCAL_NED, *fields)


class Packer:
    """Packs MAVLink 2 frames from one system/component."""

    def __init__(self, sysid, compid):
        self.sysid = sysid
        self.compid = compid
        self.seq = 0

    def pack(self, msgid, *fields):
        # MAVLink 2 drops the payload's trailing zero bytes, but always keeps the first one.
        payload = LAYOUT[msgid].pack(*fields).rstrip(b'\0') or b'\0'
        header = bytes((STX_V2, len(payload), 0, 0, self.seq, self.sysid, self.compid,
                        msgid & 0xFF, (msgid >> 8) & 0xFF, msgid >> 16))
        self.seq = (self.seq + 1) & 0xFF
        crc = x25(bytes([CRC_EXTRA[msgid]]), x25(header[1:] + payload))
        return header + payload + struct.pack('<H', crc)


class GcsClock:
    """The GCS's wall clock, read from this machine's monotonic clock.

    Each SYSTEM_TIME from the GCS gives (GCS time - arrival time) = offset - one-way delay.
    The largest of these over the last window is the offset, short by the smallest delay
    (a few ms on Wi-Fi). Older samples are only dropped when new ones come, so the estimate
    survives the GCS going away.
    """

    def __init__(self, window_s=10.0):
        self.window_ns = int(window_s * 1e9)
        self._samples = collections.deque()   # (arrival ns, offset ns), offsets decreasing

    def add(self, gcs_unix_us, arrival_ns):
        offset = gcs_unix_us * 1000 - arrival_ns
        while self._samples and self._samples[-1][1] <= offset:
            self._samples.pop()
        self._samples.append((arrival_ns, offset))
        while self._samples[0][0] < arrival_ns - self.window_ns:
            self._samples.popleft()

    def now_ns(self, local_ns):
        """GCS time (ns since the Unix epoch) at local_ns, or None before any SYSTEM_TIME."""
        return local_ns + self._samples[0][1] if self._samples else None


def px4_mode_name(custom_mode):
    main = (custom_mode >> 16) & 0xFF
    name = PX4_MAIN_MODES.get(main, f'mode {main}')
    if main == PX4_AUTO:
        sub = (custom_mode >> 24) & 0xFF
        name += '_' + PX4_AUTO_MODES.get(sub, str(sub))
    return name


class Relay:
    """Moves frames between PX4 (ser: .read/.write/.in_waiting) and the GCS (sock: UDP)."""

    def __init__(self, ser, sock, gcs_addr, link_timeout=2.0, failsafe=True, sysid=42, compid=200):
        self.ser = ser
        self.sock = sock
        self.gcs = gcs_addr
        self.link_timeout_ns = int(link_timeout * 1e9)
        self.failsafe = failsafe
        self.packer = Packer(sysid, compid)
        self.gcs_clock = GcsClock()
        self.write_lock = threading.Lock()
        self.running = True
        self.stats = collections.Counter()

        # PX4, from its heartbeat
        self.px4 = None                 # (sysid, compid)
        self.armed = False
        self.custom_mode = 0
        self.px4_rx_ns = None

        # GCS
        self.gcs_rx_ns = None           # last datagram from the GCS
        self.setpoint = None            # its last SET_POSITION_TARGET_LOCAL_NED frame
        self.setpoint_ns = 0
        self.holding = False
        self.hold_frame = None          # what is repeated while holding (stopped_setpoint)
        self.last_hold_ns = 0
        self.last_land_ns = None

    # PX4 -> GCS

    def serial_loop(self):
        buf = bytearray()
        out = bytearray()
        first_ns = 0
        while self.running:
            data = self.ser.read(max(1, self.ser.in_waiting))   # returns within the serial timeout
            now = time.monotonic_ns()
            if data:
                buf += data
                for frame in split_frames(buf):
                    if self.from_px4(frame, now):
                        if not out:
                            first_ns = now
                        out += frame
            if out and (len(out) >= FLUSH_BYTES or now - first_ns >= FLUSH_NS):
                self.send_gcs(bytes(out))
                out.clear()

    def from_px4(self, frame, now):
        """Looks at one frame from PX4. Returns False if it must not go to the GCS."""
        self.px4_rx_ns = now
        self.stats['px4'] += 1
        msgid, sysid, compid, payload = frame_header(frame)

        if msgid == HEARTBEAT and crc_ok(frame):
            custom_mode, _, autopilot, base_mode, _, _ = decode(HEARTBEAT, payload)
            if autopilot != MAV_AUTOPILOT_INVALID:
                self.px4 = (sysid, compid)
                self.armed = bool(base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
                self.custom_mode = custom_mode

        elif msgid == TIMESYNC and crc_ok(frame):
            tc1, ts1, _, _ = decode(TIMESYNC, payload)
            if tc1 != 0:
                return True                 # a reply to someone else's request: pass it on
            gcs_ns = self.gcs_clock.now_ns(time.monotonic_ns())
            if gcs_ns is not None:
                self.write_px4(self.packer.pack(TIMESYNC, gcs_ns, ts1, sysid, compid))
                self.stats['timesync'] += 1
            return False                    # answered here, so nothing else may answer it

        return True

    def send_gcs(self, data):
        try:
            self.sock.sendto(data, self.gcs)
        except OSError:                     # no Wi-Fi: telemetry is dropped, not queued
            self.stats['gcs_send_failed'] += 1

    # GCS -> PX4

    def udp_loop(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                if not self.running:
                    break
                time.sleep(0.1)
                continue
            if addr[0] != self.gcs[0]:
                self.stats['foreign'] += 1
                continue
            self.from_gcs(data, time.monotonic_ns())
            self.write_px4(data)

    def from_gcs(self, data, now):
        if self.holding:
            log.warning('GCS back after %.1f s', (now - self.gcs_rx_ns) / 1e9)
            self.holding = False
        if self.last_land_ns is not None:
            log.warning('GCS back: it has control again')
            self.last_land_ns = None
        self.gcs_rx_ns = now
        for frame in split_frames(bytearray(data)):
            self.stats['gcs'] += 1
            msgid, _, _, payload = frame_header(frame)
            if msgid == SET_POSITION_TARGET_LOCAL_NED:
                self.setpoint = frame
                self.setpoint_ns = now
            elif msgid == SYSTEM_TIME and crc_ok(frame):
                unix_us, _ = decode(SYSTEM_TIME, payload)
                if unix_us:
                    self.gcs_clock.add(unix_us, now)

    def write_px4(self, data):
        with self.write_lock:
            try:
                self.ser.write(data)
            except OSError:                 # includes pyserial's write timeout
                self.stats['px4_write_failed'] += 1

    # Failsafe

    def watchdog_step(self, now):
        """Runs every ~50 ms: repeats the last setpoint, then lands, while the GCS is quiet."""
        if self.gcs_rx_ns is None:
            return                          # the GCS never connected: nothing to protect
        quiet = now - self.gcs_rx_ns
        if quiet < HOLD_AFTER_NS:
            return

        if quiet < self.link_timeout_ns:
            streaming = self.setpoint is not None and self.gcs_rx_ns - self.setpoint_ns < SETPOINT_FRESH_NS
            if streaming and now - self.last_hold_ns >= HOLD_PERIOD_NS:
                if not self.holding:
                    self.hold_frame = stopped_setpoint(self.setpoint, self.packer)
                    log.warning('GCS quiet: repeating its last setpoint%s',
                                '' if self.hold_frame is self.setpoint else ' at zero velocity')
                    self.holding = True
                self.write_px4(self.hold_frame)
                self.last_hold_ns = now
                self.stats['held'] += 1
            return

        if not (self.failsafe and self.px4 and self.armed) or not self.should_land():
            return
        if self.last_land_ns is None or now - self.last_land_ns >= LAND_REPEAT_NS:
            if self.last_land_ns is None:
                log.error('GCS link lost for %.1f s with PX4 armed in %s: landing',
                          quiet / 1e9, px4_mode_name(self.custom_mode))
            nan = float('nan')
            self.write_px4(self.packer.pack(COMMAND_LONG, 0.0, 0.0, 0.0, 0.0, nan, nan, nan,
                                            MAV_CMD_NAV_LAND, self.px4[0], self.px4[1], 0))
            self.last_land_ns = now
            self.stats['land'] += 1

    def should_land(self):
        main = (self.custom_mode >> 16) & 0xFF
        if main in PX4_PILOT_MODES:
            return False
        if main == PX4_AUTO and (self.custom_mode >> 24) & 0xFF in PX4_AUTO_GOING_DOWN:
            return False
        return True

    def status(self, now, span_s):
        s = self.stats
        if self.px4_rx_ns is None:
            px4 = 'no PX4 yet'
        else:
            px4 = (f'px4 {"ARMED" if self.armed else "disarmed"} {px4_mode_name(self.custom_mode)} '
                   f'{s["px4"] / span_s:.0f} msg/s')
        gcs = ('no GCS yet' if self.gcs_rx_ns is None else
               f'gcs {s["gcs"] / span_s:.0f} msg/s, last {(now - self.gcs_rx_ns) / 1e6:.0f} ms ago')
        extras = ''.join(f' | {k} {s[k]}' for k in ('timesync', 'held', 'land', 'gcs_send_failed',
                                                    'px4_write_failed', 'foreign') if s[k])
        self.stats.clear()
        return f'{px4} | {gcs}{extras}'


def run_or_exit(loop):
    """Runs a relay loop; if it fails, ends the process so systemd restarts it."""
    try:
        loop()
    except Exception:
        log.exception('%s failed', loop.__name__)
        os._exit(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--gcs', required=True, help='IPv4 address of the GCS running child_link')
    ap.add_argument('--gcs-port', type=int, default=GCS_PORT, help='child_link UDP port (default %(default)s)')
    ap.add_argument('--port', type=int, default=LOCAL_PORT, help='local UDP port (default %(default)s)')
    ap.add_argument('--serial', default='/dev/serial0', help='PX4 TELEM port (default %(default)s)')
    ap.add_argument('--baud', type=int, default=115200, help="PX4's SER_TEL1_BAUD (TELEM1) (default %(default)s)")
    ap.add_argument('--link-timeout', type=float, default=2.0,
                    help='s of GCS silence before PX4 is told to land (default %(default)s)')
    ap.add_argument('--no-failsafe', action='store_true', help='never land on link loss')
    ap.add_argument('--sysid', type=int, default=42, help="MAVLink system id, child_link's too")
    ap.add_argument('--compid', type=int, default=200, help="MAVLink component id, child_link's too")
    args = ap.parse_args()
    logging.basicConfig(format='%(levelname)s %(message)s', level=logging.INFO)

    import serial   # python3-serial; imported here so the tests run without it

    ser = serial.Serial(args.serial, args.baud, timeout=0.005, write_timeout=0.5)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, 0xB8)   # DSCP EF: Wi-Fi's voice queue
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(0.5)

    relay = Relay(ser, sock, (args.gcs, args.gcs_port), args.link_timeout,
                  not args.no_failsafe, args.sysid, args.compid)
    log.info('relaying %s at %d baud <-> udp %s:%d (from local port %d); failsafe %s',
             args.serial, args.baud, args.gcs, args.gcs_port, args.port,
             'off' if args.no_failsafe else f'lands after {args.link_timeout:.1f} s')

    for loop in (relay.serial_loop, relay.udp_loop):
        threading.Thread(target=run_or_exit, args=(loop,), daemon=True).start()

    start = last_status = time.monotonic_ns()
    warned_silent = False
    try:
        while True:
            time.sleep(HOLD_PERIOD_NS / 1e9)
            now = time.monotonic_ns()
            relay.watchdog_step(now)
            silent_since = relay.px4_rx_ns or start
            if now - silent_since > PX4_SILENT_NS and not warned_silent:
                log.warning('nothing from PX4 on %s at %d baud: check the wiring (Pi TX to PX4 RX: try '
                            "swapping pins 8 and 10), and PX4's MAV_0_CONFIG and SER_TEL1_BAUD", args.serial, args.baud)
                warned_silent = True
            elif now - silent_since <= PX4_SILENT_NS:
                warned_silent = False
            if now - last_status >= STATUS_NS:
                log.info('%s', relay.status(now, (now - last_status) / 1e9))
                last_status = now
    except KeyboardInterrupt:
        pass
    finally:
        relay.running = False


if __name__ == '__main__':
    main()
