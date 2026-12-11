"""Saving a ground SLAM's mosaic per flight (the child's slam_node; the same as parent_slam).

One flight = one base name, <dir>/mosaic_<takeoff time>, never reused:
    <base>.png        the mosaic, 8-bit grey, north up, lossless
    <base>_track.jpg  the same with the flight path drawn on
    <base>.json       where it is: metres per pixel and the local North / East of the
                      top-left pixel, plus what the node adds (flight length, ...)
"""

import copy
import json
import os
import threading
import time

import cv2


def flight_name(directory, start_wall, log_dir='', taken=()):
    """Base path (no extension) for a flight's files, new for every flight:
    <directory>/mosaic_<takeoff date and time>, with _2, _3 ... if that is taken: by files on
    disk, by a debug log folder <log_dir>/flight_<same>, or by a name in `taken` (a flight
    whose files are still being written)."""
    stem = 'mosaic_' + time.strftime('%Y-%m-%d_%H-%M-%S', time.localtime(start_wall))

    def used(base):
        log = os.path.join(log_dir, log_name(base)) if log_dir else None
        return (base in taken or any(os.path.exists(base + ext) for ext in ('.png', '.json', '_track.jpg'))
                or (log is not None and os.path.exists(log)))

    base = os.path.join(directory, stem)
    n = 2
    while used(base):
        base = os.path.join(directory, f'{stem}_{n}')
        n += 1
    return base


def log_name(base):
    """The debug log folder's name for a flight: flight_<time> for mosaic_<time>."""
    return os.path.basename(base).replace('mosaic_', 'flight_', 1)


class MosaicWriter:
    """Writes a flight's mosaic in a background thread, so a slow PNG never holds up the SLAM.
    Each file is written under a temporary name and put on disk before it replaces the old
    one, so an autosave cut short, even by a power cut, never leaves a broken file."""

    def __init__(self, track_max_px=2000, log=None):
        self.track_max_px = track_max_px
        self.log = log or (lambda level, text: None)
        self.thread = None

    def busy(self):
        return self.thread is not None and self.thread.is_alive()

    def wait(self):
        if self.thread is not None:
            self.thread.join()

    def save(self, base, mosaic, trail=(), here=None, meta=None, background=True):
        """Snapshot the mosaic now and write it. With background, returns False (and writes
        nothing) if the previous write is still running."""
        if self.busy():
            if background:
                return False
            self.wait()
        snap = copy.copy(mosaic)
        snap.img = mosaic.img.copy()
        snap.score = None
        job = (base, snap, list(trail), here, dict(meta or {}))
        if background:
            self.thread = threading.Thread(target=self._write, args=job, daemon=False)
            self.thread.start()
        else:
            self._write(*job)
        return True

    def _write(self, base, snap, trail, here, meta):
        try:
            os.makedirs(os.path.dirname(base) or '.', exist_ok=True)
            _atomic(base + '.png', lambda tmp: cv2.imwrite(tmp, snap.img))
            track = snap.render(trail, here, self.track_max_px)
            _atomic(base + '_track.jpg', lambda tmp: cv2.imwrite(tmp, track, [cv2.IMWRITE_JPEG_QUALITY, 90]))
            rows, cols = snap.img.shape
            meta.update({
                'image': os.path.basename(base + '.png'),
                'metres_per_pixel': snap.res,
                'size_px': [cols, rows],
                'top_left_north_m': round(snap.n0, 4),
                'top_left_east_m': round(snap.e0, 4),
                'pixel_to_local': 'north = top_left_north_m - row * metres_per_pixel; '
                                  'east = top_left_east_m + column * metres_per_pixel',
                'keyframes_painted': snap.frames,
                'saved': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            })

            def dump(tmp):
                with open(tmp, 'w') as f:
                    json.dump(meta, f, indent=2)
                return True
            _atomic(base + '.json', dump)
            self.log('info', f'Saved {base}.png ({snap.describe()})')
        except Exception as e:      # a full disk must not take the SLAM down
            self.log('error', f'Could not save {base}.png: {e}')


def _atomic(path, write):
    root, ext = os.path.splitext(path)
    tmp = f'{root}.tmp{ext}'        # keep the extension: cv2.imwrite picks the format by it
    if not write(tmp):
        raise OSError(f'writing {tmp} failed')
    _fsync(tmp)                     # on disk before the rename: a power cut then leaves the old
    os.replace(tmp, path)           # file or the new one, not an empty one (ext4 does that)
    _fsync(os.path.dirname(path) or '.')


def _fsync(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)
