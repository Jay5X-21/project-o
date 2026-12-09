"""
Ball and grass pictures for the synthetic training set (plain numpy/OpenCV, no ROS).

    soccer_ball()      a classic black-and-white soccer ball seen from above, any rotation and
                       sun direction, as a grey image plus an alpha mask
    plain_ball()       a one-colour shiny ball (like our old red one) the same way
    load_cutouts()     real photos of the ball, cut out by prepare_cutouts.py
    grass()            a procedural top-down grass background, used when no real grass
                       photos are given

The ball pattern is a truncated icosahedron: 12 black pentagons centred on the corners of
an icosahedron, 20 white hexagons, thin dark seams between all panels.
"""

import glob
import math
import os

import cv2
import numpy as np


# ---------------------------------------------------------------- soccer ball pattern

def _icosahedron():
    p = (1 + 5 ** 0.5) / 2
    v = []
    for a in (-1, 1):
        for b in (-p, p):
            v += [(0, a, b), (a, b, 0), (b, 0, a)]
    v = np.array(v, dtype=float)
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    edge = np.min([np.linalg.norm(v[0] - w) for w in v[1:]])
    edges = [(i, j) for i in range(12) for j in range(i + 1, 12)
             if abs(np.linalg.norm(v[i] - v[j]) - edge) < 1e-6]
    return v, edges


_VERTS, _EDGES = _icosahedron()


def _pentagon_planes():
    """For each pentagon, 5 plane normals (inside = positive) through its corners."""
    planes = []
    for i, v in enumerate(_VERTS):
        nbrs = [j for a, b in _EDGES for j in (a, b) if i in (a, b) and j != i]
        corners = [(v + (_VERTS[j] - v) / 3.0) for j in nbrs]
        corners = [c / np.linalg.norm(c) for c in corners]
        # order corners around v
        ref = corners[0] - v * (corners[0] @ v)
        ref /= np.linalg.norm(ref)
        side = np.cross(v, ref)
        ang = [math.atan2(c @ side, c @ ref) for c in corners]
        corners = [c for _, c in sorted(zip(ang, corners), key=lambda t: t[0])]
        for k in range(5):
            n = np.cross(corners[k], corners[(k + 1) % 5])
            if n @ v < 0:
                n = -n
            planes.append(n / np.linalg.norm(n))
    return np.array(planes).reshape(12, 5, 3)


_PENT = _pentagon_planes()


def _seam_segments():
    """Hexagon-hexagon seams: the middle third of every icosahedron edge."""
    segs = []
    for i, j in _EDGES:
        a = _VERTS[i] + (_VERTS[j] - _VERTS[i]) / 3.0
        b = _VERTS[i] + 2.0 * (_VERTS[j] - _VERTS[i]) / 3.0
        a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
        c = np.cross(a, b)
        segs.append((a, b, c / np.linalg.norm(c)))
    return segs


_SEAMS = _seam_segments()


def _random_rotation(rng):
    q = rng.normal(size=4)
    q /= np.linalg.norm(q)
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _sphere(size):
    """Unit normals of the visible half of a sphere filling a size x size square."""
    c = (np.arange(size) + 0.5) / size * 2.0 - 1.0
    x, y = np.meshgrid(c, -c)                 # y up in the picture
    r2 = x * x + y * y
    inside = r2 <= 1.0
    z = np.sqrt(np.clip(1.0 - r2, 0.0, 1.0))
    return np.stack([x, y, z], axis=-1), inside


def _shade(normals, inside, albedo, rng, sun=None, glossy=None):
    """Lambert + ambient + a specular highlight. sun: unit vector toward the sun."""
    if sun is None:
        elev = math.radians(rng.uniform(25, 90))
        az = rng.uniform(0, 2 * math.pi)
        sun = np.array([math.cos(elev) * math.cos(az), math.cos(elev) * math.sin(az), math.sin(elev)])
    ambient = rng.uniform(0.25, 0.45)
    diffuse = np.clip(normals @ sun, 0.0, 1.0)
    light = ambient + (1.0 - ambient) * diffuse
    img = albedo * light
    glossy = rng.uniform(0.0, 0.5) if glossy is None else glossy
    if glossy > 0:
        half = sun + np.array([0, 0, 1.0])
        half /= np.linalg.norm(half)
        spec = np.clip(normals @ half, 0.0, 1.0) ** rng.uniform(20, 120)
        img = img + glossy * spec
    img = np.clip(img, 0.0, 1.0)
    img[~inside] = 0.0
    return img, sun


def soccer_ball(size, rng, supersample=3):
    """Grey soccer ball (float 0..1), alpha (0..1) and the sun direction used."""
    big = size * supersample
    normals, inside = _sphere(big)
    pts = normals.reshape(-1, 3) @ _random_rotation(rng).T

    # black pentagons
    black = np.zeros(len(pts), dtype=bool)
    for planes in _PENT:
        black |= np.all(pts @ planes.T > 0.0, axis=1)

    # seams: pentagon outlines + hexagon-hexagon edges
    width = rng.uniform(0.012, 0.025)
    seam = np.zeros(len(pts), dtype=bool)
    for planes in _PENT:
        d = pts @ planes.T
        seam |= (np.abs(d) < width).any(axis=1) & (d > -width).all(axis=1)
    for a, b, c in _SEAMS:
        near = np.abs(pts @ c) < width
        between = (np.cross(a, pts) @ c > 0) & (np.cross(pts, b) @ c > 0)
        seam |= near & between

    white, dark = rng.uniform(0.78, 0.97), rng.uniform(0.05, 0.18)
    albedo = np.where(black, dark, white)
    albedo = np.where(seam & ~black, white * rng.uniform(0.45, 0.7), albedo).reshape(big, big)

    img, sun = _shade(normals, inside, albedo, rng)
    img = cv2.resize(img.astype(np.float32), (size, size), interpolation=cv2.INTER_AREA)
    alpha = cv2.resize(inside.astype(np.float32), (size, size), interpolation=cv2.INTER_AREA)
    return img, alpha, sun


def plain_ball(size, rng, grey=None, supersample=3):
    """A one-colour shiny ball (e.g. the old red one, ~0.45 grey)."""
    big = size * supersample
    normals, inside = _sphere(big)
    grey = rng.uniform(0.35, 0.55) if grey is None else grey
    img, sun = _shade(normals, inside, np.full((big, big), grey), rng, glossy=rng.uniform(0.3, 0.8))
    img = cv2.resize(img.astype(np.float32), (size, size), interpolation=cv2.INTER_AREA)
    alpha = cv2.resize(inside.astype(np.float32), (size, size), interpolation=cv2.INTER_AREA)
    return img, alpha, sun


# ---------------------------------------------------------------- real ball photos

def load_cutouts(folder):
    """Square grey crops of the real ball (from prepare_cutouts.py): [(img 0..1, alpha 0..1)]."""
    out = []
    for path in sorted(glob.glob(os.path.join(folder, '*.png'))):
        rgba = cv2.imread(path, cv2.IMREAD_UNCHANGED)
        if rgba is None or rgba.ndim != 3 or rgba.shape[2] != 4:
            continue
        grey = cv2.cvtColor(rgba[:, :, :3], cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
        out.append((grey, rgba[:, :, 3].astype(np.float32) / 255.0))
    return out


def cutout_ball(cutouts, size, rng):
    """A random real ball photo, rotated in the image plane, resized to size x size."""
    img, alpha = cutouts[rng.integers(len(cutouts))]
    angle = rng.uniform(0, 360)
    s = img.shape[0]
    M = cv2.getRotationMatrix2D((s / 2, s / 2), angle, 1.0)
    img = cv2.warpAffine(img, M, (s, s), flags=cv2.INTER_LINEAR, borderValue=0)
    alpha = cv2.warpAffine(alpha, M, (s, s), flags=cv2.INTER_LINEAR, borderValue=0)
    if rng.random() < 0.5:
        img, alpha = img[:, ::-1], alpha[:, ::-1]
    img = cv2.resize(img, (size, size), interpolation=cv2.INTER_AREA)
    alpha = cv2.resize(alpha, (size, size), interpolation=cv2.INTER_AREA)
    # the photo's own lighting, nudged
    img = np.clip(img * rng.uniform(0.75, 1.2) + rng.uniform(-0.05, 0.05), 0, 1)
    sun = np.array([math.cos(angle), math.sin(angle), rng.uniform(0.4, 1.0)])
    return img, alpha, sun / np.linalg.norm(sun)


# ---------------------------------------------------------------- grass

def _noise(h, w, scale, rng):
    small = rng.random((max(2, h // scale), max(2, w // scale))).astype(np.float32)
    return cv2.resize(small, (w, h), interpolation=cv2.INTER_CUBIC)


def grass(h, w, rng):
    """Procedural top-down grass, grey 0..1. Patchy brightness, blade texture, dry spots."""
    base = rng.uniform(0.22, 0.6)
    img = np.full((h, w), base, np.float32)
    img += (_noise(h, w, 120, rng) - 0.5) * rng.uniform(0.05, 0.2)     # big patches
    img += (_noise(h, w, 25, rng) - 0.5) * rng.uniform(0.04, 0.12)     # clumps

    # from a few metres up a blade is about a pixel wide: grass is mostly fine mottled
    # texture (pixel noise softened a little), with faint short strokes on top
    fine = rng.normal(0, 1, (h, w)).astype(np.float32)
    fine = cv2.GaussianBlur(fine, (0, 0), rng.uniform(0.6, 1.2))
    img += fine * rng.uniform(0.04, 0.12)
    # short strokes: noise smeared along the mowing / wind direction
    k = int(rng.integers(3, 7))
    kernel = np.zeros((k, k), np.float32)
    kernel[k // 2, :] = 1.0 / k
    M = cv2.getRotationMatrix2D((k / 2 - 0.5, k / 2 - 0.5), rng.uniform(0, 180), 1)
    kernel = cv2.warpAffine(kernel, M, (k, k))
    blades = cv2.filter2D(rng.normal(0, 1, (h, w)).astype(np.float32), -1, kernel / max(kernel.sum(), 1e-6))
    img += blades * rng.uniform(0.04, 0.12)

    # dry / bare patches
    for _ in range(rng.integers(0, 4)):
        mask = np.zeros((h, w), np.float32)
        cv2.ellipse(mask, (int(rng.integers(0, w)), int(rng.integers(0, h))),
                    (int(rng.uniform(15, 90)), int(rng.uniform(10, 60))), rng.uniform(0, 180), 0, 360, 1.0, -1)
        mask = cv2.GaussianBlur(mask, (0, 0), rng.uniform(5, 20))
        img = img * (1 - mask) + mask * (img + rng.uniform(0.05, 0.25))
    return np.clip(img, 0, 1)


def load_backgrounds(folder):
    paths = []
    for ext in ('jpg', 'jpeg', 'png', 'JPG', 'JPEG', 'PNG', 'heic', 'webp'):
        paths += glob.glob(os.path.join(folder, f'**/*.{ext}'), recursive=True)
    return sorted(paths)


def photo_background(paths, h, w, rng):
    """A random crop of a real grass photo, grey 0..1, scaled so grass blades look about the
    right size (photos are usually much higher resolution than the drone camera)."""
    img = cv2.imread(paths[rng.integers(len(paths))], cv2.IMREAD_GRAYSCALE)
    if img is None:
        return grass(h, w, rng)
    scale = rng.uniform(0.6, 1.6) * max(h / img.shape[0], w / img.shape[1]) * rng.uniform(1.0, 3.0)
    img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    if img.shape[0] < h or img.shape[1] < w:
        img = cv2.resize(img, (max(w, img.shape[1]), max(h, img.shape[0])))
    y = rng.integers(0, img.shape[0] - h + 1)
    x = rng.integers(0, img.shape[1] - w + 1)
    crop = img[y:y + h, x:x + w].astype(np.float32) / 255.0
    if rng.random() < 0.5:
        crop = crop[:, ::-1]
    if rng.random() < 0.5:
        crop = crop[::-1, :]
    return np.ascontiguousarray(crop)
