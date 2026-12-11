"""2D ceiling camera: intrinsics from a checkerboard
-> ../ceiling_2d/cam_intrinsics.yaml.

Step 1 of the 2D calibration (see ../README.md). Shows the live image
of one camera from the shared memory; hold a printed checkerboard in
front of it and press space to take a view when the board is found
(drawn in colour). Take 15 or more views: the board in every part of
the image, near and far, tilted in different directions. c calibrates
(cv2.calibrateCamera, distortion k1, k2, p1, p2, k3) and saves the
result under the camera serial; the other cameras in the file are
kept. q quits without saving.

The size of the squares does not change the intrinsics, so it is not
asked for. --board is the number of INNER corners (where four squares
meet), along x and y, e.g. 9 6 for a board of 10 x 7 squares.

Needs the camera access of the robot PC like calib_2d_marker_pose.py:
ids_shm, the SHM producer services of the cameras and the camera
register (config.yaml: cameras.register).

    uv run --project ~/NeuroStun python \\
        ~/NeuroStun/camera_calibration/scripts/calib_2d_intrinsics.py \\
        --cam-idx 0 --board 9 6

Usage:
    calib_2d_intrinsics.py [--cam-idx N] [--board X Y] [--min-views N]
                           [--output FILE] [--register FILE]
"""

import argparse
import os
import sys
import time

import cv2
import numpy as np
import yaml

from calib_2d_marker_pose import CEILING, REGISTER, HERE, camera_serial, save

INTRINSICS = os.path.join(CEILING, "cam_intrinsics.yaml")
HEADER = ("# IDS GV-51FxCP-C ceiling RGB cameras: intrinsics per camera "
          "serial (camera_calibration/scripts/calib_2d_intrinsics.py)\n"
          "# CameraMatrix: 3x3 [[fx, 0, cx], [0, fy, cy], [0, 0, 1]] in "
          "px; distortion: OpenCV [k1, k2, p1, p2, k3]; reproj_err in px\n")


def board_points(cols, rows):
    """Inner corners of the checkerboard in board units (z 0).

    cols, rows
        number of inner corners along x and y

    return
        array of shape (cols * rows, 3), float32

    """
    pts = np.zeros((cols * rows, 3), np.float32)
    pts[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    return pts


def main():
    ap = argparse.ArgumentParser(
        description="2D ceiling camera: checkerboard -> cam_intrinsics.yaml")
    ap.add_argument("--cam-idx", type=int, default=0,
                    help="camera index in the SHM register (default 0)")
    ap.add_argument("--board", type=int, nargs=2, default=[9, 6],
                    metavar=("X", "Y"),
                    help="inner corners along x and y (default 9 6)")
    ap.add_argument("--min-views", type=int, default=15,
                    help="views needed before c calibrates (default 15)")
    ap.add_argument("--output", default=INTRINSICS,
                    help="cam_intrinsics.yaml (other cameras are kept)")
    ap.add_argument("--register", default=REGISTER,
                    help=f"camera register (default {REGISTER})")
    args = ap.parse_args()
    size = tuple(args.board)

    sys.path.insert(0, os.path.join(HERE, "..", "..", "ids_publishers"))
    import lib.shm_utils as shmu          # ids_publishers/lib: SHM -> BGR
    from ids_shm.api.subscribers import PrimarySubscriber

    serial = camera_serial(args.register, args.cam_idx)
    views, state = [], {"key": None, "shape": None}

    def on_frame(img, meta):
        bgr = shmu.to_bgr(img, meta)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        state["shape"] = gray.shape[::-1]
        found, corners = cv2.findChessboardCornersSB(gray, size)
        key = cv2.waitKey(1) & 0xFF
        if found and key == ord(" "):
            views.append(corners)
            print(f"view {len(views)}")
        elif key in (ord("c"), ord("q"), 27):
            state["key"] = key
        if found:
            cv2.drawChessboardCorners(bgr, size, corners, found)
        cv2.putText(bgr, f"camera {serial}: {len(views)} views "
                    f"(space = take, c = calibrate, q = quit)", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.imshow("calib_2d_intrinsics", bgr)

    sub = PrimarySubscriber(args.cam_idx, on_frame)
    try:
        sub.start()
        print(f"camera {args.cam_idx} (serial {serial}): space = take "
              f"view, c = calibrate (>= {args.min_views} views), q = quit")
        while sub.is_spinning:
            if state["key"] in (ord("q"), 27):
                break
            if state["key"] == ord("c"):
                if len(views) >= args.min_views:
                    break
                print(f"only {len(views)} views, {args.min_views} needed")
                state["key"] = None
            time.sleep(0.05)
    except KeyboardInterrupt:
        state["key"] = ord("q")
    finally:
        sub.stop()
        cv2.destroyAllWindows()
    if state["key"] != ord("c"):
        sys.exit("quit, nothing saved")

    obj = [board_points(*size)] * len(views)
    rms, mtx, dist, _, _ = cv2.calibrateCamera(obj, views, state["shape"],
                                               None, None)
    data = {}
    if os.path.exists(args.output):
        with open(args.output) as f:
            data = yaml.safe_load(f) or {}
    data = {str(k): v for k, v in data.items()}
    data[serial] = {"reproj_err": float(rms),
                    "CameraMatrix": mtx.tolist(),
                    "distortion": dist.reshape(1, -1).tolist(),
                    "serial_number": str(serial)}
    save(args.output, data, HEADER)
    print(f"{len(views)} views, RMS reprojection error {rms:.3f} px "
          f"(should be well below 1 px)")
    print(f"fx {mtx[0, 0]:.1f}  fy {mtx[1, 1]:.1f}  cx {mtx[0, 2]:.1f}  "
          f"cy {mtx[1, 2]:.1f} px")
    print(f"saved {serial} to {args.output}")


if __name__ == "__main__":
    main()
