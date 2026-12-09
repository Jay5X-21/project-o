#!/usr/bin/env python3
"""Streams the Pi Camera v2 to the GCS as JPEG over UDP, from the child's Raspberry Pi.

It replaces the XIAO ESP32-S3 Sense camera firmware and keeps its wire format, so
camera_bridge on the GCS (ros_workspace/src/camera_bridge) publishes
/drone_<ID>/camera/... unchanged.

    IMX219 1640x1232 (2x2 binned: the whole field of view)
      --ISP--> 640x480 YUV420 --simplejpeg--> JPEG --UDP, 1400-byte chunks--> camera_bridge

Each datagram is a 44-byte header and up to 1400 bytes of one JPEG frame (format:
stream_receiver.py in camera_bridge). The header carries the frame's capture time and the
datagram's send time on this Pi's monotonic clock. The bridge maps them to GCS time, so
image stamps mark capture, not arrival.

For a moving drone:
- The newest frame wins: if sending falls behind, frames are skipped, never queued. The
  socket's send buffer is kept small, so a congested link slows the sender down instead
  of queueing seconds of video.
- JPEG quality adapts once a second. It goes down fast when frames are dropped or sends
  stall, and back up slowly when there is room.
- Auto exposure uses libcamera's "short" mode: gain rises before exposure gets long.
  Outdoors it picks sub-millisecond exposures. Use --flicker 60 (or 50) under mains
  lights, and --exposure-us for a fixed exposure.

    python3 opossum_camera.py --gcs 172.20.10.4                  # drone 1, 640x480 at 30 fps
    python3 opossum_camera.py --gcs 172.20.10.4 --rotate 180 --grayscale

Needs python3-picamera2 and python3-simplejpeg (Raspberry Pi OS Bookworm).
"""
import argparse
import logging
import random
import socket
import struct
import time

log = logging.getLogger('camera')

HEADER = struct.Struct('<IBBBBIIIHHQIHHbBH')    # must match HEADER in stream_receiver.py
MAGIC = 0x4D41434F                              # b'OCAM' read as little-endian
VERSION = 1
FLAG_GRAYSCALE = 0x01
CHUNK = 1400                    # 44 + 1400 bytes fits a 1500-byte MTU without IP fragments
assert HEADER.size == 44

STREAM_PORT = 5600
STALL_ABORT_S = 1.0             # give up on a frame if sending it blocks this long
WINDOW_S = 1.0                  # quality control and stats period


class FrameSender:
    """Sends JPEG frames as chunk datagrams in camera_bridge's format."""

    def __init__(self, sock, address, device_id, width, height, grayscale):
        self.sock = sock
        self.address = address
        self.device_id = device_id
        self.flags = FLAG_GRAYSCALE if grayscale else 0
        self.width = width
        self.height = height
        self.session = random.getrandbits(16)   # random per start: the bridge resets on a change
        self.frame_id = 0

    def send(self, jpeg, capture_ns, quality, rssi):
        """Sends one frame. Returns (whole frame sent, seconds spent sending).

        Raises OSError if the network is down (no route), so the caller can tell that from
        congestion.
        """
        count = (len(jpeg) + CHUNK - 1) // CHUNK
        capture_us = capture_ns // 1000
        frame_id = self.frame_id
        self.frame_id += 1
        view = memoryview(jpeg)
        start = time.monotonic()
        for i in range(count):
            off = i * CHUNK
            tx_delay_us = max(0, time.monotonic_ns() // 1000 - capture_us)
            header = HEADER.pack(MAGIC, VERSION, self.device_id, self.flags, quality, frame_id,
                                 len(jpeg), off, i, count, capture_us, tx_delay_us & 0xFFFFFFFF,
                                 self.width, self.height, rssi, 0, self.session)
            try:
                self.sock.sendmsg([header, view[off:off + CHUNK]], [], 0, self.address)
            except socket.timeout:              # the link stayed full for STALL_ABORT_S
                return False, time.monotonic() - start
            if time.monotonic() - start > STALL_ABORT_S:
                return False, time.monotonic() - start
        return True, time.monotonic() - start


class QualityControl:
    """JPEG quality (1-100, higher = better) that settles just under what the link carries.

    Steps down fast when frames are dropped or sends stall, and up slowly when there is
    room, so it does not oscillate across the link's capacity.
    """

    def __init__(self, start, lowest, highest, adaptive=True):
        self.quality = start
        self.lowest = lowest
        self.highest = highest
        self.adaptive = adaptive

    def update(self, drop_ratio, stall_ratio):
        if self.adaptive:
            if drop_ratio > 0.10 or stall_ratio > 0.20:
                self.quality -= 4
            elif drop_ratio < 0.03 and stall_ratio < 0.05:
                self.quality += 1
            self.quality = max(self.lowest, min(self.highest, self.quality))
        return self.quality


def yuv420_planes(array, width, height):
    """Y, U and V views of a picamera2 YUV420 array (height * 3/2 rows of `stride` bytes)."""
    stride = array.shape[1]
    y = array[:height, :width]
    chroma = array[height:height * 3 // 2].reshape(height, stride // 2)   # U rows, then V rows
    return y, chroma[:height // 2, :width // 2], chroma[height // 2:, :width // 2]


def wifi_rssi(iface):
    """Signal level of iface in dBm from /proc/net/wireless, or 0 if unknown."""
    try:
        with open('/proc/net/wireless') as f:
            for line in f:
                name, _, rest = line.partition(':')
                if name.strip() == iface:
                    return max(-128, min(127, int(float(rest.split()[2]))))
    except (OSError, ValueError, IndexError):
        pass
    return 0


def open_camera(args):
    from picamera2 import Picamera2
    from libcamera import ColorSpace, Transform

    picam2 = Picamera2()
    available = picam2.camera_controls
    period_us = int(round(1e6 / args.fps))
    controls = {'FrameDurationLimits': (period_us, period_us)}
    if args.exposure_us:
        if 'ExposureTimeMode' in available:         # libcamera 0.5 and later
            controls.update(ExposureTimeMode=1, AnalogueGainMode=1)
        else:
            controls['AeEnable'] = False
        controls.update(ExposureTime=args.exposure_us, AnalogueGain=args.gain)
    elif 'AeExposureMode' in available:
        controls['AeExposureMode'] = 1              # Short: raise gain before exposure gets long
    if args.flicker:
        if 'AeFlickerMode' in available:
            controls.update(AeFlickerMode=1,        # Manual: avoid this flicker period
                            AeFlickerPeriod=int(1e6 / (2 * args.flicker)))
        else:
            log.warning('this libcamera has no flicker control (sudo apt full-upgrade); '
                        'expect rolling bands under mains lights')

    flip = args.rotate == 180
    # Sycc: full-range YUV, the colour space JPEG assumes. picamera2's default for video this
    # small is limited range (16-235), which would come out as washed-out JPEGs.
    config_args = dict(main={'size': args.size, 'format': 'YUV420'}, colour_space=ColorSpace.Sycc(),
                       transform=Transform(hflip=flip, vflip=flip), controls=controls)
    try:
        config = picam2.create_video_configuration(
            sensor={'output_size': args.sensor_size, 'bit_depth': 10}, **config_args)
    except TypeError:                                # picamera2 before 0.3.13: pick the mode by raw size
        config = picam2.create_video_configuration(raw={'size': args.sensor_size}, **config_args)
    picam2.configure(config)
    picam2.start()
    return picam2


def size(text):
    w, h = text.lower().split('x')
    return int(w), int(h)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--gcs', required=True, help='IPv4 address of the GCS running camera_bridge')
    ap.add_argument('--port', type=int, default=STREAM_PORT, help='camera_bridge UDP port (default %(default)s)')
    ap.add_argument('--id', type=int, default=1, help='drone ID: topics /drone_<ID>/camera/... (default %(default)s)')
    ap.add_argument('--size', type=size, default=(640, 480), help='stream resolution (default 640x480)')
    ap.add_argument('--fps', type=float, default=30.0, help='frame rate (default %(default)s)')
    ap.add_argument('--sensor-size', type=size, default=(1640, 1232),
                    help='IMX219 mode: 1640x1232 is the whole field of view up to 40 fps; '
                         '640x480 is a centre crop up to 90 fps (default 1640x1232)')
    ap.add_argument('--rotate', type=int, choices=(0, 180), default=0,
                    help='rotate the image 180 degrees (default 0); turns of 90 go in camera_yaw_deg on the GCS')
    ap.add_argument('--grayscale', action='store_true', help='grey JPEG: smaller frames (ArUco and SLAM only need grey)')
    ap.add_argument('--quality', type=int, default=80, help='starting JPEG quality, 1-100 (default %(default)s)')
    ap.add_argument('--quality-min', type=int, default=40, help='lowest adaptive quality (default %(default)s)')
    ap.add_argument('--quality-max', type=int, default=90, help='highest adaptive quality (default %(default)s)')
    ap.add_argument('--fixed-quality', action='store_true', help='keep --quality whatever the link does')
    ap.add_argument('--exposure-us', type=int, default=0, help='fixed exposure in microseconds; 0 = auto (default)')
    ap.add_argument('--gain', type=float, default=1.0, help='analogue gain with --exposure-us (default %(default)s)')
    ap.add_argument('--flicker', type=int, choices=(0, 50, 60), default=0,
                    help='mains frequency of the lights to avoid banding; 0 = daylight (default)')
    ap.add_argument('--sndbuf', type=int, default=65536,
                    help='socket send buffer in bytes; Linux doubles it. Bounds the queued video (default %(default)s)')
    ap.add_argument('--iface', default='wlan0', help='Wi-Fi interface for the RSSI (default %(default)s)')
    ap.add_argument('--stats-every', type=float, default=5.0, help='seconds between log lines (default %(default)s)')
    args = ap.parse_args()
    logging.basicConfig(format='%(levelname)s %(message)s', level=logging.INFO)

    import simplejpeg
    import numpy as np

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, 0xA0)       # DSCP CS5: Wi-Fi's video queue
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, args.sndbuf)
    sock.settimeout(STALL_ABORT_S)

    picam2 = open_camera(args)
    width, height = args.size
    sender = FrameSender(sock, (args.gcs, args.port), args.id, width, height, args.grayscale)
    quality = QualityControl(args.quality, args.quality_min, args.quality_max, not args.fixed_quality)
    rssi = wifi_rssi(args.iface)
    log.info('streaming %dx%d (sensor %dx%d) at %.0f fps to %s:%d as drone %d, %s',
             width, height, *args.sensor_size, args.fps, args.gcs, args.port, args.id,
             'grey' if args.grayscale else 'colour')

    window_start = last_log = time.monotonic()
    sent = aborted = net_down = 0
    sent_bytes = 0
    busy_s = 0.0
    frame_us = 1e6 / args.fps
    while True:
        request = picam2.capture_request()
        try:
            metadata = request.get_metadata()
            array = request.make_array('main')         # a copy: the buffer goes straight back
        finally:
            request.release()
        capture_ns = metadata.get('SensorTimestamp') or time.monotonic_ns()
        frame_us = metadata.get('FrameDuration', frame_us)

        q = quality.quality
        if args.grayscale:
            y = np.ascontiguousarray(array[:height, :width])
            jpeg = simplejpeg.encode_jpeg(y[:, :, None], quality=q, colorspace='GRAY')
        else:
            jpeg = simplejpeg.encode_jpeg_yuv_planes(*yuv420_planes(array, width, height), quality=q)

        try:
            ok, spent = sender.send(jpeg, capture_ns, q, rssi)
            busy_s += spent
            if ok:
                sent += 1
                sent_bytes += len(jpeg)
            else:
                aborted += 1
        except OSError:                                 # no route: Wi-Fi is down
            net_down += 1

        now = time.monotonic()
        span = now - window_start
        if span < WINDOW_S:
            continue
        fps = sent / span
        sensor_fps = 1e6 / frame_us if frame_us else 0.0
        drop_ratio = max(0.0, 1.0 - fps / sensor_fps) if sensor_fps else 0.0
        stall_ratio = busy_s / span
        if not net_down:                                # an outage is not congestion
            quality.update(drop_ratio, stall_ratio)
        rssi = wifi_rssi(args.iface)
        if now - last_log >= args.stats_every:
            log.info('%4.1f/%4.1f fps | %5.2f Mbit/s | %3d KB/frame | q %2d | rssi %d | send %2d%% | '
                     'aborted %d%s', fps, sensor_fps, sent_bytes * 8 / span / 1e6,
                     sent_bytes // sent // 1024 if sent else 0, q, rssi, round(stall_ratio * 100),
                     aborted, f' | no network for {net_down} frames' if net_down else '')
            last_log = now
        window_start = now
        sent = aborted = net_down = sent_bytes = 0
        busy_s = 0.0


if __name__ == '__main__':
    main()
