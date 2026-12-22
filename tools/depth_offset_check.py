#!/usr/bin/env python3
"""Measure the depth offset of the IDS 3D camera with an ArUco marker,
at different distances.

For every frame the script

1. detects the ArUco marker in the (undistorted) intensity image of the
   3D camera,
2. computes the marker pose with solvePnP (IPPE_SQUARE, marker size
   given in mm): the marker plane in the camera frame and z = distance
   camera -> marker centre along the optical axis,
3. masks the depth map with the marker polygon (the 4 corners, shrunk
   by --margin so the edges are left out),
4. fits a plane to the valid depth pixels inside the mask and evaluates
   it at the marker centre: the measured depth of the marker centre,
   independent of a slight tilt (the ArUco tilt from 4 corners is
   unreliable when the camera looks almost straight down, the ArUco
   distance is not); also separately for the white and the black
   squares of the marker (a time-of-flight camera can measure them
   differently).

offset = measured depth at the marker centre - ArUco z (mm).  Positive:
the depth map says the marker is farther away than it is.
Depth and intensity image are on the same pixel grid (same sensor, same
undistortion), so the corners found in the intensity image are valid in
the depth map.  The depth map is Z along the optical axis, like the
ArUco z: ShmCamera converts the camera's range (distance along each
pixel's ray, Coord3D_C16 "Range" in UncalibratedC) to Z.

How to measure: position the camera above the marker with the robot
(pendant), looking at it roughly
straight down, at one distance; press m in the window -> --frames
frames are averaged into one row of the table.  Repeat at other
distances (e.g. 200, 300, 400, 500, 600 mm).  + / - change the
exposure time live (x1.25 per key, within EXPOSURE_RANGE_US: a much
longer one stopped the camera; ids_shm 1.0.12 exposure control,
needs Controls: ExposureController: True in the camera's ids_shm
config); the value applied is shown and saved per row
(exposure_us).  The camera keeps the last value after the script
ends, until its ids_shm service is restarted (then the config value
again).  q (or Esc) ends: the
table, a linear fit offset = a + b * distance and a CSV
(debug/logs/depth_offset_<date>_<time>.csv) are written.
The script does not move the robot; it reads the camera through
ids_shm, like ids_3d_target_pub.py (stop that first: only one program
can read the camera this way).  Exposure etc.: ids_shm configuration.

Run:
    source /opt/ros/jazzy/setup.bash && \
        source ~/ws_fanuc/install/setup.bash
    uv run --project ~/NeuroStun python \
        ~/NeuroStun/tools/depth_offset_check.py \
        --marker-mm 100 [--id 23] [--dict DICT_6X6_250] [--frames 30] \
        [--margin 0.15] [--depth-offset MM]

    --marker-mm   side length of the BLACK square of the marker in mm
                  (measure it!)
    --id          marker id to use (default: any; the first one found)
    --margin      fraction of the marker size left out at the edges of
                  the mask (default 0.15)
    --depth-offset  mm added to every depth value before the comparison
                  (default 0), the same as --depth-offset of
                  ids_3d_target_pub.py: run once with 0 to measure the
                  offset, then with the correction to check it
"""

import argparse
import csv
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ids_publishers"))
from ids_3d_target_pub import ShmCamera, DEFAULT_SERIAL, DEBUG_DIR

WINDOW = "depth_offset_check  (m = measure, +/- = exposure, q = quit)"
EXPOSURE_RANGE_US = (25.0, 1000.0)   # +/- stay inside: much longer stopped the camera (no frames, 21.12.2026)
EXPOSURE_STEP = 1.25                 # factor per + / - key


def detect(gray, dictionary, marker_id):
    """Corners (4x2, px; order TL, TR, BR, BL) and id of the marker, or
    (None, None).

    """
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX            # sub-pixel corners: exact distance
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(dictionary), params)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return None, None
    for c, i in zip(corners, ids.flatten()):
        if marker_id is None or i == marker_id:
            return c.reshape(4, 2).astype(np.float64), int(i)
    return None, None


def marker_pose(corners, size_mm, K):
    """(R, t) of the marker in the camera frame (t in mm) with solvePnP
    IPPE_SQUARE, or None.

    """
    h = size_mm / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)   # TL, TR, BR, BL
    ok, rvec, tvec = cv2.solvePnP(obj, np.ascontiguousarray(corners).reshape(-1, 1, 2), K, None,
                                   flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    return cv2.Rodrigues(rvec)[0], tvec.reshape(3)


def measure(gray, depth, corners, R, t, K, margin):
    """Compare the depth map inside the marker with the ArUco distance;
    returns a dict of results (mm).
    A plane z = a*u + b*v + c is fitted to the valid depth pixels in the
    mask (thousands of points, one round of 3-sigma outlier removal) and
    evaluated at the pixel of the marker centre; offset = that depth -
    ArUco z.
    The ArUco tilt is NOT used for this: from 4 corners it is unreliable
    when the camera looks almost straight down.

    """
    centre = corners.mean(axis=0)
    inner = centre + (corners - centre) * (1.0 - 2.0 * margin)              # shrink towards the centre
    mask = np.zeros(depth.shape, np.uint8)
    cv2.fillPoly(mask, [np.round(inner).astype(np.int32)], 1)
    v, u = np.nonzero(mask)
    d = depth[v, u].astype(np.float64)
    ok = np.isfinite(d) & (d > 0)
    u, v, d, g = u[ok].astype(float), v[ok].astype(float), d[ok], gray[v[ok], u[ok]].astype(float)
    if len(d) < 30:
        return None
    A = np.column_stack([u, v, np.ones(len(u))])
    keep = np.ones(len(d), bool)
    for _ in range(2):                                                      # fit, drop > 3 sigma, fit again
        coef = np.linalg.lstsq(A[keep], d[keep], rcond=None)[0]
        res = d - A @ coef
        keep = np.abs(res) < 3 * max(res[keep].std(), 1e-6)
    uc, vc = K[0, 0] * t[0] / t[2] + K[0, 2], K[1, 1] * t[1] / t[2] + K[1, 2]   # marker centre in the image
    depth_centre = coef @ [uc, vc, 1.0]
    offset = depth_centre - t[2]
    white = g > (g.min() + g.max()) / 2                                     # bright = white squares
    res = d - A @ coef                                                      # per pixel, relative to the plane
    # depth-plane tilt: normal of the fitted plane in camera coordinates (Z = a*u + b*v + c, u = fx*X/Z + cx ...)
    na = np.array([coef[0] * K[0, 0], coef[1] * K[1, 1], 0.0])             # dZ/dX*Z, dZ/dY*Z (small-angle)
    tilt = np.degrees(np.arctan(np.hypot(*na[:2]) / max(depth_centre, 1e-6)))
    return {"aruco_z": t[2], "aruco_dist": np.linalg.norm(t), "u_px": uc, "v_px": vc, "tilt_deg": tilt,
            "n_px": int(keep.sum()),
            "depth_mean": d[keep].mean(), "depth_median": np.median(d[keep]), "depth_std": res[keep].std(),
            "depth_centre": depth_centre, "offset": offset,
            "offset_white": offset + (res[keep & white].mean() if (keep & white).any() else np.nan),
            "offset_black": offset + (res[keep & ~white].mean() if (keep & ~white).any() else np.nan),
            "mask": inner}


COLUMNS = ["aruco_z", "aruco_dist", "u_px", "v_px", "tilt_deg", "n_px", "depth_mean", "depth_median", "depth_std", "depth_centre",
           "offset", "offset_white", "offset_black"]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--marker-mm", type=float, required=True, help="side of the black marker square in mm")
    ap.add_argument("--id", type=int, default=None, help="marker id (default: the first one found)")
    ap.add_argument("--dict", default="DICT_6X6_250", help="ArUco dictionary (default DICT_6X6_250)")
    ap.add_argument("--frames", type=int, default=30, help="frames averaged per measurement (default 30)")
    ap.add_argument("--margin", type=float, default=0.15, help="edge fraction left out of the mask (default 0.15)")
    ap.add_argument("--depth-offset", type=float, default=0.0,
                    help="mm added to every depth value before the comparison, as --depth-offset of "
                         "ids_3d_target_pub.py (default 0): measure with the value you want to check")
    ap.add_argument("--serial", default=DEFAULT_SERIAL)
    ap.add_argument("--out", default=DEBUG_DIR, help="folder for the CSV (default ~/NeuroStun/debug/logs)")
    args = ap.parse_args()
    if args.marker_mm < 5.0:
        ap.error(f"--marker-mm {args.marker_mm:g}: the side of the black square in mm (e.g. 268), not in m")

    dictionary = getattr(cv2.aruco, args.dict)
    cam = ShmCamera(args.serial)
    K = cam.K                                            # the images are undistorted: no distortion in solvePnP
    try:
        exposure = cam.sub.controls.exposure             # ids_shm live exposure control (producer applies it)
    except Exception as e:                               # noqa: BLE001 - older ids_shm / no control block
        exposure = None
        print(f"exposure control not available ({e}): + / - do nothing")
    print(f"depth offset {args.depth_offset:+.1f} mm is added to every depth value")
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    rows, collecting = [], []
    print("position the camera above the marker, press m to measure (q = quit)")
    try:
        while True:
            frame = cam.grab(colormap=False)
            if frame is None:
                continue
            gray, depth = frame[0], frame[1] + np.float32(args.depth_offset)   # NaN stays NaN
            corners, mid = detect(gray, dictionary, args.id)
            res = None
            if corners is not None:
                pose = marker_pose(corners, args.marker_mm, K)
                if pose is not None:
                    res = measure(gray, depth, corners, *pose, K, args.margin)

            img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            if res is not None:
                cv2.polylines(img, [np.round(corners).astype(np.int32)], True, (0, 255, 0), 2)
                cv2.polylines(img, [np.round(res["mask"]).astype(np.int32)], True, (0, 0, 255), 1)
                lines = [f"id {mid}  ArUco z {res['aruco_z']:.1f} mm  tilt {res['tilt_deg']:.1f} deg",
                         f"depth {res['depth_mean']:.1f} mm (std {res['depth_std']:.1f}, {res['n_px']} px)",
                         f"offset {res['offset']:+.1f} mm  white {res['offset_white']:+.1f}  black "
                         f"{res['offset_black']:+.1f}"]
            else:
                lines = ["no marker" if corners is None else "marker found, no valid depth / pose"]
            if exposure is not None:
                lines.append(f"{exposure.status}" + (" (applying ...)" if exposure.pending else "") + "  +/- to change")
            if collecting:
                lines.append(f"measuring {len(collecting)}/{args.frames} ...")
            for k, text in enumerate(lines):
                cv2.putText(img, text, (10, 30 + 30 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
                cv2.putText(img, text, (10, 30 + 30 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.imshow(WINDOW, img)

            # collect frames of the current measurement (started with m)
            if collecting and res is not None:
                collecting.append(res)
            if collecting and len(collecting) >= args.frames:
                vals = {c: float(np.mean([r[c] for r in collecting])) for c in COLUMNS}
                vals["offset_std_frames"] = float(np.std([r["offset"] for r in collecting]))
                vals["exposure_us"] = float(exposure.value_us) if exposure is not None else float("nan")
                rows.append(vals)
                print(f"#{len(rows)}: marker centre at pixel ({vals['u_px']:.0f}, {vals['v_px']:.0f}) | "
                      f"ArUco z {vals['aruco_z']:7.1f} mm | depth {vals['depth_mean']:7.1f} mm | "
                      f"offset {vals['offset']:+6.1f} mm (white {vals['offset_white']:+6.1f}, black "
                      f"{vals['offset_black']:+6.1f}, frame std {vals['offset_std_frames']:.1f}) | "
                      f"tilt {vals['tilt_deg']:.1f} deg | exposure {vals['exposure_us']:.0f} us")
                collecting = []

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key in (ord("+"), ord("="), ord("-")) and exposure is not None:
                us = exposure.value_us * (EXPOSURE_STEP if key != ord("-") else 1.0 / EXPOSURE_STEP)
                us = min(max(us, EXPOSURE_RANGE_US[0]), EXPOSURE_RANGE_US[1])
                exposure.set_us(us)
                print(f"exposure -> {us:.0f} us (allowed {EXPOSURE_RANGE_US[0]:g}..{EXPOSURE_RANGE_US[1]:g} us)")
                if collecting:
                    collecting = []
                    print("exposure changed: running measurement cancelled, press m again")
                continue
            if key == ord("m"):
                if exposure is not None and exposure.pending:
                    print("exposure not applied yet - press m again in a moment")
                    continue
                if res is None:
                    print("no marker / no valid depth - not measured")
                else:
                    collecting = [res]                        # this frame + the next ones
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()
        cv2.destroyAllWindows()

    if not rows:
        print("no measurements")
        return
    os.makedirs(os.path.expanduser(args.out), exist_ok=True)
    path = os.path.join(os.path.expanduser(args.out), time.strftime("depth_offset_%Y%m%d_%H%M%S") + ".csv")
    cols = COLUMNS + ["offset_std_frames", "exposure_us"]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in rows:
            w.writerow([f"{r[c]:.3f}" for c in cols])
    print(f"\n{'ArUco z':>9} {'depth':>8} {'offset':>8} {'white':>7} {'black':>7} {'tilt':>6}   [mm, deg]")
    for r in rows:
        print(f"{r['aruco_z']:9.1f} {r['depth_mean']:8.1f} {r['offset']:+8.1f} {r['offset_white']:+7.1f} "
              f"{r['offset_black']:+7.1f} {r['tilt_deg']:6.1f}")
    z = np.array([r["aruco_z"] for r in rows])
    o = np.array([r["offset"] for r in rows])
    print(f"\nmean offset {o.mean():+.1f} mm (std {o.std():.1f} over {len(rows)} distances), measured with "
          f"--depth-offset {args.depth_offset:+.1f}")
    if len(rows) >= 2 and np.ptp(z) > 1:
        b, a = np.polyfit(z, o, 1)
        print(f"fit: offset = {a:+.1f} mm {b * 1000:+.1f} mm per m of distance  "
              f"(constant offset -> --depth-offset {args.depth_offset - o.mean():+.1f} in ids_3d_target_pub.py)")
    print(f"CSV: {path}")


if __name__ == "__main__":
    main()
