"""
Receiver for the child camera's UDP JPEG stream. Needs no ROS.

Sender: child/pi/opossum_camera.py on the child's Pi. Each datagram is a
44-byte header plus up to 1400 bytes of one JPEG frame. Frames are rebuilt
from chunks. A frame that is still incomplete when a newer one completes is
dropped, so the output never goes backwards in time and never waits on a
lost packet.

Image stamps: every datagram carries the drone's capture time and its send
time. The smallest (arrival - send) seen over the last few seconds maps the
drone's clock onto this machine's clock to within the minimum network delay
(a few ms), so Frame.stamp is when the image was captured, not when it arrived.

Run it directly to watch a stream (needs opencv-python):

    python3 stream_receiver.py               # one window per drone + stats
    python3 stream_receiver.py --no-window   # stats only
"""
import argparse
import collections
import socket
import struct
import time
from dataclasses import dataclass

HEADER = struct.Struct('<IBBBBIIIHHQIHHbBH')
MAGIC = 0x4D41434F  # b'OCAM' little-endian
VERSION = 1
FLAG_GRAYSCALE = 0x01
DEFAULT_PORT = 5600

assert HEADER.size == 44, 'must match HEADER in child/pi/opossum_camera.py'


@dataclass
class Frame:
    device_id: int
    frame_id: int
    jpeg: bytes
    width: int
    height: int
    quality: int       # JPEG quality the drone used (Pi: 1-100, higher = better)
    rssi: int          # drone's Wi-Fi RSSI in dBm, 0 = unknown
    grayscale: bool
    stamp: float       # capture time, this machine's clock (time.time() seconds)
    received: float    # when the last chunk arrived (time.time() seconds)
    lost_before: int   # frames lost between the previous delivered frame and this one


class ClockOffset:
    """Sliding-window minimum of (host arrival - device send time)."""

    def __init__(self, window_s=10.0):
        self.window_s = window_s
        self._samples = collections.deque()  # (arrival, offset), offsets increasing

    def add(self, arrival, device_send):
        offset = arrival - device_send
        while self._samples and self._samples[-1][1] >= offset:
            self._samples.pop()
        self._samples.append((arrival, offset))
        while self._samples[0][0] < arrival - self.window_s:
            self._samples.popleft()

    @property
    def offset(self):
        return self._samples[0][1]


class _Partial:
    __slots__ = ('buf', 'have', 'got', 'count')

    def __init__(self, length, count):
        self.buf = bytearray(length)
        self.have = bytearray(count)
        self.got = 0
        self.count = count


class _Device:
    def __init__(self, session):
        self.session = session
        self.last_done = None   # frame_id of the last delivered frame
        self.pending = {}       # frame_id -> _Partial
        self.clock = ClockOffset()


class StreamReceiver:
    def __init__(self, port=DEFAULT_PORT, bind_address='0.0.0.0',
                 recv_buffer=4 << 20, max_pending=4):
        self.max_pending = max_pending
        self.bad_packets = 0
        self._devices = {}
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, recv_buffer)
        self.sock.bind((bind_address, port))
        # The OS may cap this (Linux: net.core.rmem_max); report what we got.
        self.recv_buffer = self.sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)

    def close(self):
        self.sock.close()

    def receive(self, timeout=0.5):
        """Returns the next complete frame, or None if none completes within timeout."""
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self.sock.settimeout(remaining)
            try:
                data = self.sock.recv(2048)
            except socket.timeout:
                return None
            frame = self.handle_packet(data, time.time())
            if frame is not None:
                return frame

    def handle_packet(self, data, arrival):
        """Feeds one datagram; returns a Frame when it completes one."""
        if len(data) < HEADER.size:
            self.bad_packets += 1
            return None
        (magic, version, dev_id, flags, quality, frame_id, frame_len, offset,
         index, count, capture_us, tx_delay_us, width, height, rssi, _reserved,
         session) = HEADER.unpack_from(data)
        payload = memoryview(data)[HEADER.size:]
        if (magic != MAGIC or version != VERSION or count == 0 or index >= count
                or offset + len(payload) > frame_len):
            self.bad_packets += 1
            return None

        dev = self._devices.get(dev_id)
        if dev is None or dev.session != session:   # new drone, or it rebooted
            dev = self._devices[dev_id] = _Device(session)
        dev.clock.add(arrival, (capture_us + tx_delay_us) * 1e-6)

        if dev.last_done is not None and frame_id <= dev.last_done:
            return None   # late chunk of a frame already delivered or given up on

        part = dev.pending.get(frame_id)
        if part is None:
            part = dev.pending[frame_id] = _Partial(frame_len, count)
            if len(dev.pending) > self.max_pending:
                del dev.pending[min(dev.pending)]
                if frame_id not in dev.pending:
                    return None
        if len(part.buf) != frame_len or part.count != count or part.have[index]:
            return None
        part.have[index] = 1
        part.got += 1
        part.buf[offset:offset + len(payload)] = payload
        if part.got < part.count:
            return None

        for fid in [f for f in dev.pending if f <= frame_id]:
            del dev.pending[fid]
        lost = 0 if dev.last_done is None else frame_id - dev.last_done - 1
        dev.last_done = frame_id
        return Frame(
            device_id=dev_id, frame_id=frame_id, jpeg=bytes(part.buf),
            width=width, height=height, quality=quality, rssi=rssi,
            grayscale=bool(flags & FLAG_GRAYSCALE),
            stamp=capture_us * 1e-6 + dev.clock.offset,
            received=arrival, lost_before=lost)


def decode(frame, grayscale=False):
    """JPEG -> numpy image (BGR, or single channel if grayscale)."""
    import cv2
    import numpy as np
    flag = cv2.IMREAD_GRAYSCALE if grayscale else cv2.IMREAD_COLOR
    return cv2.imdecode(np.frombuffer(frame.jpeg, np.uint8), flag)


class RateStats:
    """Per-drone frame rate, bitrate, loss and latency over a reporting period."""

    def __init__(self, period=1.0):
        self.period = period
        self._reset(None)

    def _reset(self, start):
        self.start = start
        self.frames = self.bytes = self.lost = 0
        self.latency_sum = 0.0

    def add(self, f):
        """Adds a frame; returns a summary line once per period, else None."""
        if self.start is None:
            self.start = f.received
        self.frames += 1
        self.bytes += len(f.jpeg)
        self.lost += f.lost_before
        self.latency_sum += f.received - f.stamp
        span = f.received - self.start
        if span < self.period:
            return None
        line = (f'drone {f.device_id}: {f.width}x{f.height} {self.frames / span:5.1f} fps'
                f'  {self.bytes * 8 / span / 1e6:5.2f} Mbit/s  q {f.quality:2d}'
                f'  rssi {f.rssi:4d} dBm'
                f'  lost {100 * self.lost / (self.frames + self.lost):4.1f}%'
                f'  latency {1000 * self.latency_sum / self.frames:4.0f} ms')
        self._reset(f.received)
        return line


def main():
    ap = argparse.ArgumentParser(description='Watch the drone camera UDP stream.')
    ap.add_argument('--port', type=int, default=DEFAULT_PORT)
    ap.add_argument('--bind', default='0.0.0.0')
    ap.add_argument('--no-window', action='store_true', help='print stats only')
    args = ap.parse_args()

    rx = StreamReceiver(args.port, args.bind)
    print(f'listening on udp {args.bind}:{args.port} '
          f'(receive buffer {rx.recv_buffer // 1024} KB); Ctrl-C or q to quit')
    if not args.no_window:
        import cv2

    stats = collections.defaultdict(RateStats)
    last_frame = time.monotonic()
    try:
        while True:
            f = rx.receive()
            if f is None:
                if time.monotonic() - last_frame > 3:
                    print('no frames yet: check the drone\'s destination IP/port and firewall')
                    last_frame = time.monotonic()
                continue
            last_frame = time.monotonic()
            line = stats[f.device_id].add(f)
            if line:
                print(line)
            if args.no_window:
                continue
            img = decode(f)
            if img is None:
                continue
            cv2.putText(img, f'q{f.quality} {f.rssi}dBm', (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imshow(f'drone {f.device_id}', img)
            if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                break
    except KeyboardInterrupt:
        pass
    finally:
        rx.close()


if __name__ == '__main__':
    main()
