#!/usr/bin/env python3
"""Show the point cloud of the IDS 3D flange camera, twice side by side:

- left:  the old way, before 22.12.2026: the camera's value (distance
         along each pixel's ray, "Range", Scan3dOutputMode UncalibratedC)
         taken as Z along the optical axis, + --old-offset (-21 mm, the
         depth offset of that time);
- right: as ids_3d_target_pub.py uses it now: ShmCamera converts the
         range to Z = range / sqrt(1 + x^2 + y^2), x, y = normalised pixel
         coordinates, + depth_offset_mm of
         camera_calibration/flange_3d/depth_offset.yaml.

Looking at a flat surface (e.g. the empty table, camera straight down),
the left one is curved (the edges too far away) if the camera gives the
range; the right one is flat.

--frames frames are averaged per pixel (less noise); every --stride-th
pixel is plotted.  The terminal shows the median Z of both versions in
rings round the image centre.  The figure is saved as PNG into
debug/logs/ and opened in a window (rotate with the mouse).

The script reads the camera through ids_shm like ids_3d_target_pub.py:
stop that first (only one program can read the camera this way).  It
does not move the robot and changes nothing on the camera.

Run:
    source /opt/ros/jazzy/setup.bash && \\
        source ~/ws_fanuc/install/setup.bash
    uv run --project ~/NeuroStun python \\
        ~/NeuroStun/ids_publishers/view_point_cloud.py [--frames 10] [--stride 6]
"""

import argparse
import os
import time
import warnings

import numpy as np
import yaml

from ids_3d_target_pub import DEBUG_DIR, DEFAULT_SERIAL, DEPTH_OFFSET_FILE, ShmCamera

OLD_OFFSET = -21.0        # mm, depth_offset_mm before 22.12.2026 (range taken as Z)


def main():
    """Grab --frames frames, average the depth, plot both point clouds."""
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--frames", type=int, default=10, help="frames averaged per pixel (default 10)")
    ap.add_argument("--stride", type=int, default=6, help="plot every n-th pixel in x and y (default 6)")
    ap.add_argument("--old-offset", type=float, default=OLD_OFFSET,
                    help=f"mm added in the left (old) version (default {OLD_OFFSET:g})")
    ap.add_argument("--serial", default=DEFAULT_SERIAL)
    args = ap.parse_args()
    with open(DEPTH_OFFSET_FILE) as f:
        offset = float(yaml.safe_load(f)["depth_offset_mm"])     # what the 3D publisher adds now

    cam = ShmCamera(args.serial)
    try:
        depths = []
        while len(depths) < args.frames:
            frame = cam.grab(colormap=False)
            if frame is not None:
                depths.append(frame[1])
        K, range_to_z = cam.K, cam.range_to_z
    finally:
        cam.close()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)          # pixels without any valid depth stay NaN
        z_now = np.nanmean(np.stack(depths), axis=0)             # mm, Z from ShmCamera.grab() (undistorted grid)
    rng = z_now / range_to_z                                     # back to the camera's value (range along the ray)

    h, w = z_now.shape
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    xn, yn = (u - cx) / fx, (v - cy) / fy
    versions = {
        f"old: range taken as Z\n(offset {args.old_offset:+g} mm, before 22.12.2026)": rng + args.old_offset,
        f"now: range converted to Z\n(as the 3D publisher, offset {offset:+g} mm)": z_now + offset,
    }

    # rings round the image centre: is a flat surface flat?
    r = np.hypot(u - cx, v - cy)
    rings = ((0, 100), (100, 200), (200, 300), (300, 400), (400, 500), (500, 600), (600, 900))
    print(f"{args.frames} frames, image {w} x {h}, fx {fx:.1f} cx {cx:.1f} cy {cy:.1f}")
    print("median Z (mm) by distance of the pixel from the image centre:")
    print("   px from centre  " + "  ".join(f"{lo:3d}-{hi:<3d}" for lo, hi in rings))
    for name, z in versions.items():
        vals = []
        for lo, hi in rings:
            s = (r >= lo) & (r < hi) & np.isfinite(z)
            vals.append(f"{np.median(z[s]):7.1f}" if s.sum() > 50 else "      -")
        print(f"   {name.splitlines()[0][:15]:15s}  " + "  ".join(vals))

    import matplotlib.pyplot as plt                               # after the camera: the window must not block it

    sl = (slice(None, None, args.stride), slice(None, None, args.stride))
    fig = plt.figure(figsize=(15, 7))
    zs = [z[sl][np.isfinite(z[sl])] for z in versions.values()]
    lo, hi = np.percentile(np.concatenate(zs), [1, 99])          # same colour scale and height range for both
    for i, (name, z) in enumerate(versions.items(), 1):
        zz = z[sl]
        ok = np.isfinite(zz)
        X, Y, Z = (xn[sl] * zz)[ok], (yn[sl] * zz)[ok], zz[ok]
        ax = fig.add_subplot(1, 2, i, projection="3d")
        p = ax.scatter(X, Y, -Z, c=Z, cmap="Blues_r", vmin=lo, vmax=hi, s=1)   # -Z: the camera looks down
        ax.set_title(name, fontsize=10)
        ax.set_xlabel("x (mm)")
        ax.set_ylabel("y (mm)")
        ax.set_zlabel("-Z (mm)")
        ax.set_zlim(-hi - 10, -lo + 10)
        ax.view_init(elev=8, azim=-60)
        fig.colorbar(p, ax=ax, shrink=0.6, label="Z (mm), distance along the optical axis")
    fig.suptitle(f"3D camera point cloud ({args.frames} frames averaged, every {args.stride}th pixel)")
    fig.tight_layout()
    os.makedirs(DEBUG_DIR, exist_ok=True)
    path = os.path.join(DEBUG_DIR, time.strftime("point_cloud_%Y%m%d_%H%M%S") + ".png")
    fig.savefig(path, dpi=110)
    print(f"saved {path}")
    plt.show()


if __name__ == "__main__":
    main()
