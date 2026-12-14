#!/usr/bin/env python3
"""Turn a panorama sky image (equirectangular, 2:1) into the cubemap file Gazebo's <sky> needs.

Gazebo (ogre2) only takes a DDS cubemap in <sky><cubemap_uri>; sky downloads are usually one
2:1 panorama. This writes an uncompressed 32-bit DDS cubemap next to it.

    python3 scripts/gen_skybox.py Worlds/skybox/<panorama>.dds
        [--out Worlds/skybox/<panorama>_cubemap.dds] [--face 256] [--yaw-deg 0]

Needs Pillow and numpy. The sky is Z-up as Gazebo is; --yaw-deg turns it about the vertical
(moves the sun round the horizon).
"""
import argparse
import math
import os
import struct
import sys

import numpy as np
from PIL import Image

# Direction of a face texel in cubemap space, for a, b in [-1, 1] (a right, b down), in the
# file's face order +X, -X, +Y, -Y, +Z, -Z.
FACES = (
    lambda a, b: (np.ones_like(a), -b, -a),
    lambda a, b: (-np.ones_like(a), -b, a),
    lambda a, b: (a, np.ones_like(a), b),
    lambda a, b: (a, -np.ones_like(a), -b),
    lambda a, b: (a, -b, np.ones_like(a)),
    lambda a, b: (-a, -b, -np.ones_like(a)),
)
DDS_HEADER_FLAGS = 0x100F        # caps, height, width, pixel format, pitch
DDS_PIXEL_FLAGS = 0x41           # RGB with alpha
DDS_CAPS = 0x1008                # texture, complex
DDS_CAPS2_CUBEMAP = 0xFE00       # cubemap with all six faces
DEFAULT_FACE_PX = 256


def face_directions(face, size):
    """World direction (x, y, z arrays, Z up, not normalised) of each texel of a face.
    Gazebo's sky shader looks the cubemap up with z negated, so z is negated back here."""
    centres = (np.arange(size) + 0.5) / size * 2.0 - 1.0
    a, b = np.meshgrid(centres, centres)
    x, y, z = FACES[face](a, b)
    return x, y, -z


def panorama_uv(x, y, z, yaw_rad=0.0):
    """Where a world direction falls in the panorama: u, v in [0, 1), v = 0 at the zenith."""
    azimuth = np.arctan2(y, x) + yaw_rad
    elevation = np.arctan2(z, np.hypot(x, y))
    u = (0.5 - azimuth / (2.0 * math.pi)) % 1.0
    v = np.clip(0.5 - elevation / math.pi, 0.0, 1.0)
    return u, v


def sample(panorama, u, v):
    """Bilinear lookup in an (h, w, c) float image; wraps sideways, clamps at the poles."""
    height, width = panorama.shape[:2]
    px = u * width - 0.5
    py = np.clip(v * height - 0.5, 0.0, height - 1.0)
    x0 = np.floor(px).astype(int)
    y0 = np.minimum(np.floor(py).astype(int), height - 2)
    fx = (px - x0)[..., None]
    fy = (py - y0)[..., None]
    x1 = (x0 + 1) % width
    x0 = x0 % width
    top = panorama[y0, x0] * (1 - fx) + panorama[y0, x1] * fx
    bottom = panorama[y0 + 1, x0] * (1 - fx) + panorama[y0 + 1, x1] * fx
    return top * (1 - fy) + bottom * fy


def cubemap_faces(panorama, size, yaw_rad=0.0):
    """Six (size, size, 3) uint8 RGB faces in file order."""
    faces = []
    for face in range(len(FACES)):
        u, v = panorama_uv(*face_directions(face, size), yaw_rad)
        faces.append(np.clip(np.rint(sample(panorama, u, v)), 0, 255).astype(np.uint8))
    return faces


def dds_bytes(faces):
    """An uncompressed BGRA DDS cubemap holding the six RGB faces."""
    size = faces[0].shape[0]
    pixel_format = struct.pack("<2I4s5I", 32, DDS_PIXEL_FLAGS, b"\0\0\0\0", 32,
                               0x00FF0000, 0x0000FF00, 0x000000FF, 0xFF000000)
    header = (struct.pack("<7I", 124, DDS_HEADER_FLAGS, size, size, size * 4, 0, 1)
              + bytes(44) + pixel_format
              + struct.pack("<5I", DDS_CAPS, DDS_CAPS2_CUBEMAP, 0, 0, 0))
    body = b""
    for face in faces:
        alpha = np.full(face.shape[:2] + (1,), 255, np.uint8)
        body += np.concatenate([face[..., ::-1], alpha], axis=2).tobytes()
    return b"DDS " + header + body


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("panorama", help="2:1 sky image (DDS, PNG, JPG)")
    parser.add_argument("--out", help="cubemap to write (default: <panorama>_cubemap.dds)")
    parser.add_argument("--face", type=int, default=DEFAULT_FACE_PX, help="face size in pixels")
    parser.add_argument("--yaw-deg", type=float, default=0.0, help="turn the sky about vertical")
    args = parser.parse_args(argv)
    image = np.asarray(Image.open(args.panorama).convert("RGB"), dtype=np.float64)
    if image.shape[1] != 2 * image.shape[0]:
        print("%s is %dx%d, not a 2:1 panorama" % (args.panorama, image.shape[1], image.shape[0]),
              file=sys.stderr)
        return 1
    out = args.out or os.path.splitext(args.panorama)[0] + "_cubemap.dds"
    data = dds_bytes(cubemap_faces(image, args.face, math.radians(args.yaw_deg)))
    with open(out, "wb") as handle:
        handle.write(data)
    print("wrote %s (%d px faces, %.1f MB)" % (out, args.face, len(data) / 1e6))
    return 0


if __name__ == "__main__":
    sys.exit(main())
