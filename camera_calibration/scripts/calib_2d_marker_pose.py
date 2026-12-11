"""2D ceiling camera: pose of the floor ArUco marker in the camera (T_cam_marker) -> ../ceiling_2d/marker_poses.yaml.

Step 2 of the 2D calibration (see ../README.md): reads one camera from the shared memory for a few seconds, detects the marker in every frame, solves its pose from the
4 corners and the camera intrinsics (cv2.solvePnP, SOLVEPNP_IPPE_SQUARE) and averages all samples (rotation:
quaternion eigen-average, translation: mean). The result is stored per camera serial, other cameras in the file are
kept.

Marker frame (same as cv2 SOLVEPNP_IPPE_SQUARE and calib_2d_robot_base.py): origin = centre of the black square,
x to the right, y up, z out of the marker; corners top left (-s/2, s/2), top right (s/2, s/2), bottom right
(s/2, -s/2), bottom left (-s/2, -s/2), s = side of the black square.

Needs the camera access of the robot PC: ids_shm (wheel in /opt/ids_shm), the SHM producer services of the cameras and
the camera register /etc/ids-shm/cameras.csv. Run in the ids_publishers environment:

    uv run --project ~/NeuroStun python ~/NeuroStun/camera_calibration/scripts/calib_2d_marker_pose.py \\
        --cam-idx 0 --gui

Usage:
    calib_2d_marker_pose.py [--cam-idx N] [--marker-size M] [--marker-id ID] [--dict NAME] [--duration S] [--gui]
                            [--intrinsics FILE] [--output FILE] [--register FILE] [--reset]
"""

import argparse
import os
import sys
import time

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))                  # repo root, for cell_config.py
from cell_config import CONFIG, path as config_path  # noqa: E402  (config.yaml)
CEILING = os.path.join(config_path(CONFIG["paths"]["calibration"]), "ceiling_2d")   # config.yaml: paths
INTRINSICS = os.path.join(CEILING, "cam_intrinsics.yaml")
MARKER_POSES = os.path.join(CEILING, "marker_poses.yaml")
REGISTER = config_path(CONFIG["cameras"]["register"])   # config.yaml
HEADER = ("# IDS GV-51FxCP-C ceiling RGB cameras: pose of the floor ArUco marker per camera serial "
          "(camera_calibration/scripts/calib_2d_marker_pose.py)\n"
          "# transform: 4x4 T_cam_marker (marker in camera frame, m); rvec/tvec: same pose as OpenCV Rodrigues vector "
          "/ translation\n")


def marker_object_points(size):
    """The 4 corners of the black square in the marker frame (m), ArUco order TL, TR, BR, BL."""
    h = size / 2.0
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float64)


def load_intrinsics(path, serial):
    """(camera matrix 3x3, distortion) of camera `serial` from cam_intrinsics.yaml."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    if str(serial) not in {str(k) for k in data}:
        sys.exit(f"camera {serial} has no intrinsics in {path}: calibrate it first (step 1, ../README.md)")
    cam = {str(k): v for k, v in data.items()}[str(serial)]
    return np.array(cam["CameraMatrix"], dtype=np.float64), np.array(cam["distortion"], dtype=np.float64).reshape(-1)


def make_detector(dict_name):
    """ArUco detector for e.g. '6X6_250'; works with the old (detectMarkers) and new (ArucoDetector) OpenCV API."""
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, f"DICT_{dict_name}"))
    if hasattr(cv2.aruco, "ArucoDetector"):
        det = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return det.detectMarkers
    params = cv2.aruco.DetectorParameters_create()
    return lambda img: cv2.aruco.detectMarkers(img, dictionary, parameters=params)


def marker_pose(gray, detect, obj_pts, cam_mtx, dist, marker_id):
    """(id, rvec, tvec, corners) of `marker_id` (None = first found) in a grey image, or None."""
    corners, ids, _ = detect(gray)
    if ids is None:
        return None
    for corner, mid in zip(corners, ids.flatten()):
        if marker_id is not None and mid != marker_id:
            continue
        ok, rvec, tvec = cv2.solvePnP(obj_pts, corner.reshape(4, 2).astype(np.float64), cam_mtx, dist,
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if ok:
            return int(mid), rvec.reshape(3), tvec.reshape(3), corner
    return None


def rot_to_quat(R):
    """Rotation matrix -> unit quaternion (w, x, y, z)."""
    w = np.sqrt(max(0.0, 1.0 + np.trace(R))) / 2.0
    x = np.copysign(np.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0, R[1, 0] - R[0, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def quat_to_rot(q):
    """Unit quaternion (w, x, y, z) -> rotation matrix."""
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def average_pose(samples):
    """Average (rvec, tvec) samples: rotation by quaternion eigen-averaging, translation by the mean.

    Returns (rotation 3x3, rvec, tvec, tvec standard deviation).
    """
    M = np.zeros((4, 4))
    for rvec, _ in samples:
        q = rot_to_quat(cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))[0])
        M += np.outer(q, q)
    vals, vecs = np.linalg.eigh(M / len(samples))
    R = quat_to_rot(vecs[:, np.argmax(vals)])
    tvecs = np.array([t for _, t in samples])
    return R, cv2.Rodrigues(R)[0].reshape(3), tvecs.mean(axis=0), tvecs.std(axis=0)


def entry(serial, marker_id, dict_name, size, samples):
    """The marker_poses.yaml entry of one camera (same keys as before)."""
    R, rvec, tvec, tstd = average_pose(samples)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, tvec
    return {"dictionary": dict_name, "marker_id": int(marker_id), "marker_size": float(size),
            "num_samples": len(samples), "pose_convention": "marker in camera frame (T_cam_marker)",
            "rotation_matrix": R.tolist(), "rvec": rvec.tolist(), "serial_number": str(serial),
            "transform": T.tolist(), "tvec": tvec.tolist(), "tvec_std": tstd.tolist()}


def save(path, data, header):
    """Write the per-serial YAML (serials quoted, one flow list per matrix row) with a comment header."""
    class Dumper(yaml.SafeDumper):
        pass

    def flow_list(dumper, value):
        flow = all(not isinstance(v, (list, dict)) for v in value)
        return dumper.represent_sequence("tag:yaml.org,2002:seq", value, flow_style=flow)
    Dumper.add_representer(list, flow_list)
    with open(path, "w") as f:
        f.write(header)
        yaml.dump({str(k): v for k, v in data.items()}, f, Dumper=Dumper, sort_keys=False, width=200)


def camera_serial(register, cam_idx):
    """Serial of camera index `cam_idx` from the ids_shm camera register."""
    from ids_shm.api.register import load_device_register_csv
    cams = [c for c in load_device_register_csv(register) if c.idx == cam_idx]
    if not cams:
        sys.exit(f"camera index {cam_idx} not in {register}")
    return str(cams[0].serial)


def main():
    ap = argparse.ArgumentParser(description="2D ceiling camera: floor marker pose -> marker_poses.yaml")
    ap.add_argument("--cam-idx", type=int, default=0, help="camera index in the SHM register (default 0)")
    ap.add_argument("--marker-size", type=float, default=0.268, help="side of the black square in m (default 0.268)")
    ap.add_argument("--marker-id", type=int, default=23, help="marker id (default 23; -1 = first found)")
    ap.add_argument("--dict", default="6X6_250", help="ArUco dictionary without DICT_ (default 6X6_250)")
    ap.add_argument("--duration", type=float, default=5.0, help="s of frames to average (default 5)")
    ap.add_argument("--gui", action="store_true", help="live view with the detected marker and its axes")
    ap.add_argument("--intrinsics", default=INTRINSICS, help="cam_intrinsics.yaml")
    ap.add_argument("--output", default=MARKER_POSES, help="marker_poses.yaml (other cameras in it are kept)")
    ap.add_argument("--register", default=REGISTER, help=f"camera register (default {REGISTER})")
    ap.add_argument("--reset", action="store_true", help="start with an empty output file")
    args = ap.parse_args()
    if not 0 < args.marker_size <= 2.0:
        ap.error(f"--marker-size {args.marker_size:g}: the side of the black square in m (e.g. 0.268), not in mm")
    marker_id = None if args.marker_id < 0 else args.marker_id

    sys.path.insert(0, os.path.join(HERE, "..", "..", "ids_publishers"))
    import lib.shm_utils as shmu                                   # ids_publishers/lib: SHM frame -> BGR
    from ids_shm.api.subscribers import PrimarySubscriber

    serial = camera_serial(args.register, args.cam_idx)
    cam_mtx, dist = load_intrinsics(args.intrinsics, serial)
    obj_pts = marker_object_points(args.marker_size)
    detect = make_detector(args.dict)
    samples, ids, stop = [], [], [False]

    def on_frame(img, meta):
        bgr = shmu.to_bgr(img, meta)
        found = marker_pose(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), detect, obj_pts, cam_mtx, dist, marker_id)
        if found:
            mid, rvec, tvec, corner = found
            samples.append((rvec, tvec))
            ids.append(mid)
            if args.gui:
                cv2.aruco.drawDetectedMarkers(bgr, [corner], np.array([[mid]]))
                cv2.drawFrameAxes(bgr, cam_mtx, dist, rvec, tvec, args.marker_size / 2)
        if args.gui:
            cv2.putText(bgr, f"camera {serial}: {len(samples)} samples (q = stop)", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            cv2.imshow("calib_2d_marker_pose", bgr)
            if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                stop[0] = True

    sub = PrimarySubscriber(args.cam_idx, on_frame)
    try:
        sub.start()
        print(f"camera {args.cam_idx} (serial {serial}): collecting for {args.duration:.1f} s ...")
        end = time.time() + args.duration
        while sub.is_spinning and not stop[0] and time.time() < end:
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        sub.stop()
        if args.gui:
            cv2.destroyAllWindows()

    if not samples:
        sys.exit("no marker detected: is it in the image (--gui), right dictionary / id, enough light?")
    use_id = marker_id if marker_id is not None else max(set(ids), key=ids.count)
    samples = [s for s, i in zip(samples, ids) if i == use_id]
    data = {} if args.reset or not os.path.exists(args.output) else (yaml.safe_load(open(args.output)) or {})
    data = {str(k): v for k, v in data.items()}
    data[serial] = entry(serial, use_id, args.dict, args.marker_size, samples)
    save(args.output, data, HEADER)
    e = data[serial]
    print(f"marker id {use_id}: {e['num_samples']} samples")
    print(f"tvec      {np.round(e['tvec'], 4).tolist()} m (marker centre in the camera)")
    print(f"tvec std  {np.round(np.array(e['tvec_std']) * 1000, 2).tolist()} mm (should be well below 1 mm)")
    print(f"saved {serial} to {args.output}")


if __name__ == "__main__":
    main()
