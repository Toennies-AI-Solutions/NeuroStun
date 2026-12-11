#!/usr/bin/env python3
"""Capture intensity images of the IDS 3D flange camera, e.g. the
images of the hand-eye calibration.

Live view of the intensity image as the models of ids_3d_target_pub.py
get it (undistorted, colour map COLORMAP_PINK); space saves the current
image as PNG (without the text overlay) into
~/NeuroStun/debug/frames_3d (other folder: --out), q (or Esc) quits.
File names: 3d_<date>_<time>_<ms>.png.
With the first image, intrinsics.yaml is written into the same folder:
the camera matrix (fx fy cx cy) of the factory calibration that ids_shm
reads from the camera, and dist 0, because the saved images are already
undistorted with it.  scripts/hand_eye_calib.py uses this file when the
images are hand-eye images (--out .../camera_calibration/scripts/images).
The script does not move the robot; it reads the camera through
ids_shm, like ids_3d_target_pub.py (stop that first: only one program
can read the camera this way).  Exposure etc.: ids_shm configuration.

Run:
    source /opt/ros/jazzy/setup.bash && \
        source ~/ws_fanuc/install/setup.bash
    uv run --project ~/NeuroStun python \
        ~/NeuroStun/tools/capture_3d_frames.py [--out DIR]
"""

import argparse
import os
import sys
import time

import cv2
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ids_publishers"))
from ids_3d_target_pub import ShmCamera, DEFAULT_SERIAL

OUT_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "debug", "frames_3d"))
WINDOW = "capture_3d_frames  (space = save, q = quit)"


def write_intrinsics(cam, folder):
    """Write folder/intrinsics.yaml: camera matrix of the undistorted
    images of `cam` (from the factory calibration in ids_shm), dist 0,
    image size.

    """
    h, w = cam.maps[0].shape[:2]
    K = cam.K
    path = os.path.join(folder, "intrinsics.yaml")
    with open(path, "w") as f:
        f.write(f"# Camera {DEFAULT_SERIAL}: camera matrix of the images in this folder, from the factory\n"
                "# calibration of the camera (read through ids_shm, written by tools/capture_3d_frames.py).\n"
                "# The images are already undistorted with it, so dist is 0.\n")
        yaml.safe_dump({"fx": float(K[0, 0]), "fy": float(K[1, 1]), "cx": float(K[0, 2]), "cy": float(K[1, 2]),
                        "dist": [0.0] * 5, "width": int(w), "height": int(h)}, f, sort_keys=False)
    print(f"saved {path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=OUT_DIR, help=f"folder for the images and intrinsics.yaml (default {OUT_DIR})")
    out_dir = os.path.abspath(os.path.expanduser(ap.parse_args().out))

    cam = ShmCamera(DEFAULT_SERIAL)                         # the camera of ids_3d_target_pub.py
    saved = 0
    try:
        print(f"images go to {out_dir}; space = save, q = quit")
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        while True:
            frame = cam.grab()                              # intensity with COLORMAP_PINK: what the models get
            if frame is None:
                continue
            img = frame[0]
            view = img.copy()
            text = f"saved {saved}"
            cv2.putText(view, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(view, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow(WINDOW, view)
            key = cv2.waitKey(1) & 0xFF
            if key == ord(" "):
                os.makedirs(out_dir, exist_ok=True)
                if saved == 0:
                    write_intrinsics(cam, out_dir)
                t = time.time()
                name = (time.strftime("3d_%Y%m%d_%H%M%S", time.localtime(t))
                        + f"_{int(t * 1000) % 1000:03d}.png")
                path = os.path.join(out_dir, name)
                cv2.imwrite(path, img)
                saved += 1
                print(f"saved {path}")
            elif key in (ord("q"), 27):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()
        cv2.destroyAllWindows()
        print(f"{saved} images saved in {out_dir}")


if __name__ == "__main__":
    main()
