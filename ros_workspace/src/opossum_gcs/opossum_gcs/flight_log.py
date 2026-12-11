"""Per-flight debug log of a ground SLAM (the child's slam_node, the parent's parent_slam),
with no ROS: everything needed to replay the SLAM offline and see what went wrong
(slam_replay.py).

<log_dir>/flight_<takeoff time>/
    meta.json          settings, SLAM parameters, camera intrinsics and mount, versions, topics
    frames.jsonl       one line per frame the SLAM processed: its image file, capture time,
                       the prior and platform tags it was given (exactly), the flight
                       controller telemetry behind the prior, the result (state, pose,
                       inliers, map size, keyframe, loop closure), timing
    frames/000001.png  those frames exactly as the SLAM saw them: 8-bit grey, lossless, or
    frames/000001.jpg  the camera's own JPEG, byte for byte, when the SLAM decoded one
    poses.jsonl        the flight controller telemetry as received, with its arrival time
    events.jsonl       flight controller state changes, SLAM state changes, loop closures,
                       mosaic saves, warnings and errors
    map.npz            the landmark map at the end: points (NED, ground at z = 0),
                       descriptors, keyframe of each, times seen and matched

Times: `t` is the node's monotonic clock (seconds), `stamp` the camera's capture time.
All writing happens in a background thread. If the disk falls behind, log images are
dropped (and counted in events.jsonl), never SLAM frames; text lines are always kept.
Every SYNC_PERIOD the files are pushed to disk (os.sync), so a power cut loses only the last
few seconds. Without that, Linux keeps up to ~30 s in memory and a cut leaves empty files.
"""

import json
import os
import queue
import shutil
import subprocess
import threading
import time

import cv2
import numpy as np

MAX_PENDING_IMAGES = 60         # images waiting to be written before new ones are dropped
MIN_FREE_BYTES = 1e9            # less free disk than this at the start: no images this flight
SYNC_PERIOD = 2.0               # s between pushes to disk


def as_list(a):
    """numpy array -> nested list of plain floats (json keeps every digit, for exact replay)."""
    return None if a is None else np.asarray(a, dtype=float).tolist()


class FlightLog:

    def __init__(self, directory, images=True, max_mb=3000.0, png_level=1, log=None):
        self.dir = directory
        self.log = log or (lambda level, text: None)
        os.makedirs(os.path.join(directory, 'frames'), exist_ok=True)
        self.images = images
        self.max_bytes = max_mb * 1e6
        self.png_level = png_level
        self.bytes = 0
        self.frames = 0
        self.images_written = 0
        self.images_dropped = 0
        self.pending_images = 0
        self.full = False
        self.closed = False
        self.lock = threading.Lock()
        self.queue = queue.Queue()
        self.files = {}
        self.thread = threading.Thread(target=self._run, name='flight_log', daemon=True)
        self.thread.start()
        self.flushed = threading.Event()        # the writer flushed its files: time to sync
        self.closing = threading.Event()
        self.syncer = threading.Thread(target=self._sync, name='flight_log_sync', daemon=True)
        self.syncer.start()

        free = shutil.disk_usage(directory).free
        if images and free < MIN_FREE_BYTES:
            self.images = False
            self.event('warning', text=f'only {free / 1e6:.0f} MB free: no images in this log')

    # ------------------------------------------------------------ producers

    def meta(self, meta):
        """Write (or rewrite) meta.json."""
        self._put(('json', 'meta.json', dict(meta)))

    def event(self, kind, **fields):
        self._line('events.jsonl', dict(t=time.monotonic(), wall=time.time(), kind=kind, **fields))

    def pose(self, **fields):
        self._line('poses.jsonl', dict(t=time.monotonic(), **fields))

    def frame(self, record, gray=None, encoded=None, ext='.jpg'):
        """Log one processed frame: its 8-bit image (saved as PNG), or the `encoded` bytes the
        SLAM decoded it from (saved as they are, as <ext>). Returns the image file name, or
        None if not saved."""
        with self.lock:
            self.frames += 1
            index = self.frames
            save = self.images and not self.full and (gray is not None or encoded is not None)
            if save and self.pending_images >= MAX_PENDING_IMAGES:
                save = False
                self.images_dropped += 1
                if self.images_dropped in (1, 10, 100) or self.images_dropped % 1000 == 0:
                    self.event('warning', text=f'disk too slow: {self.images_dropped} log images dropped')
            if save:
                self.pending_images += 1
        name = None
        if save and encoded is not None:
            name = f'frames/{index:06d}{ext}'
            self._put(('raw', name, bytes(encoded)))
        elif save:
            name = f'frames/{index:06d}.png'
            self._put(('png', name, gray.copy()))
        self._line('frames.jsonl', dict(i=index, image=name, t=time.monotonic(), **record))
        return name

    def save_map(self, **arrays):
        self._put(('npz', 'map.npz', {k: np.asarray(v) for k, v in arrays.items()}))

    def close(self):
        """Write everything still queued, then close the files. Blocks until done."""
        if self.closed:
            return
        self.event('log_closed', frames=self.frames, images=self.images_written,
                   images_dropped=self.images_dropped, megabytes=round(self.bytes / 1e6, 1))
        self.closed = True
        self.queue.put(('stop',))
        self.thread.join()
        self.closing.set()
        self.flushed.set()
        self.syncer.join()

    def _line(self, name, record):
        self._put(('line', name, record))

    def _put(self, item):
        if not self.closed:
            self.queue.put(item)

    # --------------------------------------------------------------- writer

    def _file(self, name):
        f = self.files.get(name)
        if f is None:
            f = self.files[name] = open(os.path.join(self.dir, name), 'a', buffering=1 << 16)
        return f

    def _run(self):
        last_flush = time.monotonic()
        while True:
            item = self.queue.get()
            try:
                if item[0] == 'stop':
                    break
                self._write(item)
            except Exception as e:          # a full disk must not take the SLAM down
                self.log('error', f'flight log: {e}')
            if time.monotonic() - last_flush > 1.0:     # a crash loses at most ~1 s of lines
                for f in self.files.values():
                    f.flush()
                self.flushed.set()
                last_flush = time.monotonic()
        for f in self.files.values():
            f.close()
        self.files.clear()

    def _sync(self):
        """Push what the writer wrote to disk, at most every SYNC_PERIOD, and once at the end.
        Its own thread: a slow SD card then delays nothing else."""
        while True:
            self.flushed.wait()
            self.flushed.clear()
            last = self.closing.is_set()        # set only once the writer has finished
            try:
                os.sync()
            except (AttributeError, OSError):
                pass
            if last:
                return
            self.closing.wait(SYNC_PERIOD)

    def _write(self, item):
        kind, name = item[0], item[1]
        if kind == 'line':
            self._file(name).write(json.dumps(item[2], separators=(',', ':')) + '\n')
        elif kind in ('png', 'raw'):
            with self.lock:
                self.pending_images -= 1
            if kind == 'png':
                ok, buf = cv2.imencode('.png', item[2], [cv2.IMWRITE_PNG_COMPRESSION, self.png_level])
                if not ok:
                    raise OSError(f'could not encode {name}')
                data = buf.tobytes()
            else:
                data = item[2]
            with open(os.path.join(self.dir, name), 'wb') as f:
                f.write(data)
            self.bytes += len(data)
            self.images_written += 1
            if self.bytes > self.max_bytes and not self.full:
                self.full = True
                self._file('events.jsonl').write(json.dumps(dict(
                    t=time.monotonic(), wall=time.time(), kind='warning',
                    text=f'log reached {self.max_bytes / 1e6:.0f} MB: no more images this flight')) + '\n')
        elif kind == 'json':
            path = os.path.join(self.dir, name)
            with open(path + '.tmp', 'w') as f:
                json.dump(item[2], f, indent=2)
            os.replace(path + '.tmp', path)
        elif kind == 'npz':
            np.savez_compressed(os.path.join(self.dir, name), **item[2])


def git_commit():
    """The repo's commit this code came from, if it can tell (for meta.json)."""
    try:
        here = os.path.dirname(os.path.abspath(__file__))
        out = subprocess.run(['git', '-C', here, 'rev-parse', '--short', 'HEAD'],
                             capture_output=True, text=True, timeout=2.0)
        return out.stdout.strip() or None
    except Exception:
        return None


def read_jsonl(path):
    """Lines of a .jsonl file; a last line cut short by a crash is skipped."""
    out = []
    if not os.path.exists(path):
        return out
    with open(path) as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out
