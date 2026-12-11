#!/usr/bin/env python3
"""Eye-in-hand calibration of the flange camera against one fixed ArUco
marker.

Camera on the flange, one ArUco marker fixed in the cell. Reads
pose_NN.png / pose_NN.pose pairs from a folder, detects the marker,
estimates X = T_flange<-camera_optical with all OpenCV hand-eye
methods, refines it by minimising the corner reprojection error, prints
the result as a URDF origin (fanuc_flange -> camera_optical) and writes
it to a YAML file (default hand_eye_result.yaml).

Input: a folder (../scripts/images) with pairs
    pose_01.png  (camera intensity image)
    pose_01.pose (robot pose, line
                "controller: X .. Y .. Z .. mm W .. P .. R .. deg")
Output: X = T_flange<-camera (camera optical frame: Z forward, X right,
Y down in the image).

Robot poses are FANUC WORLD (UFRAME 0) = wbase. WPR = fixed axes:
R = Rz(R) Ry(P) Rx(W).
The pose must be the FLANGE (UTOOL 0 or a UTOOL with zero offset).

Usage:
    cd ~/NeuroStun/camera_calibration/flange_3d
    ~/venvs/handeye/bin/python ../scripts/hand_eye_calib.py ../scripts/images \
        --marker-size 268
    ~/venvs/handeye/bin/python ../scripts/hand_eye_calib.py ../scripts/images \
        --marker-size 268 --self-calib     (rough intrinsics, check only)

Its own environment (OpenCV 4: OpenCV 5 of the repo environment has no
cv2.calibrateHandEye), see ../README.md, "Calibrate".

Intrinsics: by default <folder>/intrinsics.yaml, written by
../../tools/capture_3d_frames.py together with the images (camera matrix
from the factory calibration in ids_shm, dist 0 because the saved images
are already undistorted). Another file: --intrinsics FILE with
    fx: ..  fy: ..  cx: ..  cy: ..
    dist: [k1, k2, p1, p2, k3]     (0 for undistorted images)
    width: ..  height: ..          (optional, checked against the images)
"""
import argparse, glob, os, re, sys
import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

POSE_RE = re.compile(r"controller:\s+X\s+(\S+)\s+Y\s+(\S+)\s+Z\s+(\S+) mm\s+W\s+(\S+)\s+P\s+(\S+)\s+R\s+(\S+)")


def T(R, t):
    """Return the 4x4 homogeneous transform with rotation R (3x3) and
    translation t.

    """
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = np.ravel(t); return M


def detector(dict_name):
    """Build an ArUco detector for the named cv2.aruco dictionary
    (e.g. "DICT_6X6_250").
    Detector parameters are loosened for big, distorted markers and use
    subpixel corner refinement. Works with both the old (detectMarkers)
    and new (ArucoDetector) OpenCV API. Returns a function
    img -> (corners, ids, rejected).

    """
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    p = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, "DetectorParameters_create") \
        else cv2.aruco.DetectorParameters()
    # Big marker cells, curved edges from lens distortion, IR hot spot -> defaults miss some images.
    p.adaptiveThreshWinSizeMin, p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep = 23, 253, 20
    p.polygonalApproxAccuracyRate = 0.08
    p.errorCorrectionRate = 0.8
    p.minDistanceToBorder = 0
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.cornerRefinementWinSize = 9
    if hasattr(cv2.aruco, "ArucoDetector"):
        det = cv2.aruco.ArucoDetector(dic, p)
        return lambda img: det.detectMarkers(img)
    return lambda img: cv2.aruco.detectMarkers(img, dic, parameters=p)


def load(folder, dict_name, marker_id):
    """Load all usable image/pose pairs from folder.
    For every <name>.png with a matching <name>.pose, parse the
    controller pose (X Y Z in mm, W P R in deg, fixed axes xyz) and
    detect marker_id in the image. Pairs without a pose line or without
    the marker are skipped with a message. Returns a list of
    (png basename, uv corners (4, 2) in px, T_base<-flange 4x4 in m).

    """
    detect = detector(dict_name)
    data = []
    for png in sorted(glob.glob(os.path.join(folder, "*.png"))):
        pose = png[:-4] + ".pose"
        if not os.path.exists(pose):
            continue
        m = POSE_RE.search(open(pose).read())
        if not m:
            print(f"  skip {os.path.basename(pose)}: no controller line"); continue
        x, y, z, w, p, r = map(float, m.groups())
        Tbf = T(Rot.from_euler("xyz", [w, p, r], degrees=True).as_matrix(), np.array([x, y, z]) / 1000.0)
        corners, ids, _ = detect(cv2.imread(png, cv2.IMREAD_GRAYSCALE))
        if ids is None or marker_id not in ids.ravel():
            print(f"  skip {os.path.basename(png)}: marker {marker_id} not found"); continue
        uv = corners[list(ids.ravel()).index(marker_id)].reshape(4, 2).astype(np.float64)
        data.append((os.path.basename(png), uv, Tbf))
    return data


def marker_obj(s):
    """Return the 4 marker corners (4, 3) in the marker frame for side
    length s (m).

    """
    h = s / 2  # ArUco corner order: TL, TR, BR, BL; marker Z out of the paper
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


def residuals(x, data, obj, K, D, intr_free):
    """Reprojection residuals of all marker corners for least_squares.
    x[0:6] is X = T_flange<-camera, x[6:12] is B = T_base<-marker
    (rotation vector in rad, translation in m). If intr_free,
    x[12:17] = f, cx, cy, k1, k2 replace K and D. Returns the stacked
    (projected - detected) corner offsets in px.

    """
    X = T(Rot.from_rotvec(x[0:3]).as_matrix(), x[3:6])
    B = T(Rot.from_rotvec(x[6:9]).as_matrix(), x[9:12])
    if intr_free:
        f, cx, cy, k1, k2 = x[12:17]
        K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]]); D = np.array([k1, k2, 0, 0, 0.0])
    r = []
    for _, uv, Tbf in data:
        Tct = np.linalg.inv(Tbf @ X) @ B
        pr, _ = cv2.projectPoints(obj, cv2.Rodrigues(Tct[:3, :3])[0], Tct[:3, 3], K, D)
        r.append((pr.reshape(4, 2) - uv).ravel())
    return np.concatenate(r)


def fmt(Tm):
    """Format a 4x4 transform as translation in mm and fixed-axes xyz
    rpy in deg.

    """
    return f"xyz[mm]={np.round(Tm[:3, 3] * 1000, 1)}  rpy[deg]={np.round(Rot.from_matrix(Tm[:3, :3]).as_euler('xyz', True), 2)}"


def main():
    """Run the calibration: parse arguments, solve, refine, validate,
    print and save YAML.

    """
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--marker-size", type=float, required=True, help="black square side length [mm], measured")
    ap.add_argument("--dict", default="DICT_6X6_250")
    ap.add_argument("--id", type=int, default=23)
    ap.add_argument("--intrinsics", help="YAML with fx fy cx cy dist (default: <folder>/intrinsics.yaml "
                                         "from tools/capture_3d_frames.py)")
    ap.add_argument("--self-calib", action="store_true", help="also estimate f, cx, cy, k1, k2 (rough)")
    ap.add_argument("--out", default="hand_eye_result.yaml")
    a = ap.parse_args()
    if a.marker_size < 5.0:
        ap.error(f"--marker-size {a.marker_size:g}: the side of the black square in mm (e.g. 268), not in m")
    if not a.intrinsics and not a.self_calib:
        a.intrinsics = os.path.join(a.folder, "intrinsics.yaml")
        if not os.path.exists(a.intrinsics):
            sys.exit(f"no {a.intrinsics}: take the images with tools/capture_3d_frames.py --out {a.folder} "
                     "(it writes the file), or give --intrinsics FILE or --self-calib")

    data = load(a.folder, a.dict, a.id)
    print(f"{len(data)} usable image/pose pairs")
    if len(data) < 5:
        sys.exit("need at least 5")
    obj = marker_obj(a.marker_size / 1000.0)
    h, w = cv2.imread(os.path.join(a.folder, data[0][0]), 0).shape

    if a.intrinsics:
        c = yaml.safe_load(open(a.intrinsics))
        print(f"intrinsics from {a.intrinsics}")
        if "width" in c and (c["width"], c["height"]) != (w, h):
            sys.exit(f"images are {w} x {h}, {a.intrinsics} is for {c['width']} x {c['height']}")
        K = np.array([[c["fx"], 0, c["cx"]], [0, c["fy"], c["cy"]], [0, 0, 1.0]])
        D = np.array(c.get("dist", [0, 0, 0, 0, 0]), dtype=np.float64)
    else:
        K = np.array([[0.7 * w, 0, w / 2], [0, 0.7 * w, h / 2], [0, 0, 1.0]]); D = np.zeros(5)

    # 1) Marker pose per image (PnP), 2) OpenCV hand-eye with all methods
    Rg, tg, Rt, tt = [], [], [], []
    for _, uv, Tbf in data:
        _, rv, tv = cv2.solvePnP(obj, uv, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        Rg.append(Tbf[:3, :3]); tg.append(Tbf[:3, 3]); Rt.append(cv2.Rodrigues(rv)[0]); tt.append(tv.ravel())
    methods = {"TSAI": cv2.CALIB_HAND_EYE_TSAI, "PARK": cv2.CALIB_HAND_EYE_PARK,
               "HORAUD": cv2.CALIB_HAND_EYE_HORAUD, "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
               "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS}
    print("\nOpenCV calibrateHandEye  (X = T_flange<-camera):")
    sols = {}
    for n, mth in methods.items():
        R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=mth)
        sols[n] = T(R, t); print(f"  {n:10s} {fmt(sols[n])}")
    X0 = sols["PARK"]

    # 3) Refine: minimise reprojection error of all corners (X and marker-in-base together)
    Bs = [Tbf @ X0 @ T(R, t) for (_, _, Tbf), R, t in zip(data, Rt, tt)]
    B0 = T(Bs[0][:3, :3], np.median([b[:3, 3] for b in Bs], 0))
    x0 = np.r_[Rot.from_matrix(X0[:3, :3]).as_rotvec(), X0[:3, 3], Rot.from_matrix(B0[:3, :3]).as_rotvec(), B0[:3, 3]]
    if a.self_calib:
        x0 = np.r_[x0, K[0, 0], K[0, 2], K[1, 2], D[0], D[1]]
    sol = least_squares(residuals, x0, args=(data, obj, K, D, a.self_calib), method="lm", x_scale="jac")
    X = T(Rot.from_rotvec(sol.x[0:3]).as_matrix(), sol.x[3:6])
    B = T(Rot.from_rotvec(sol.x[6:9]).as_matrix(), sol.x[9:12])
    res = sol.fun.reshape(-1, 4, 2)
    print(f"\nRefined (reprojection):  {fmt(X)}")
    if a.self_calib:
        f, cx, cy, k1, k2 = sol.x[12:17]
        print(f"  self-calibrated: f={f:.1f} cx={cx:.1f} cy={cy:.1f} k1={k1:.3f} k2={k2:.3f}  (rough, use SDK values)")
    print(f"  rms reprojection {np.sqrt(np.mean(res ** 2)):.2f} px; per image:")
    for (n, _, _), e in zip(data, res):
        print(f"    {n}  {np.sqrt(np.mean(e ** 2)):.2f} px")

    # 4) Validation: marker in base from each image with the refined X must be the same point
    if not a.self_calib:
        P = np.array([(Tbf @ X @ T(R, t))[:3, 3] for (_, _, Tbf), R, t in zip(data, Rt, tt)]) * 1000
        dev = np.linalg.norm(P - P.mean(0), axis=1)
        print(f"\nMarker centre in wbase per image: mean {P.mean(0).round(1)} mm, "
              f"deviation mean {dev.mean():.1f} / max {dev.max():.1f} mm")
    else:
        print(f"\nMarker centre in wbase: {np.round(B[:3, 3] * 1000, 1)} mm")

    rpy = Rot.from_matrix(X[:3, :3]).as_euler("xyz")
    print("\nURDF (child of fanuc_flange):")
    print(f'  <origin xyz="{X[0,3]:.4f} {X[1,3]:.4f} {X[2,3]:.4f}" rpy="{rpy[0]:.5f} {rpy[1]:.5f} {rpy[2]:.5f}" />')
    yaml.safe_dump({"parent": "fanuc_flange", "child": "camera_optical",
                    "xyz_m": X[:3, 3].round(6).tolist(), "rpy_rad": rpy.round(6).tolist(),
                    "quat_xyzw": Rot.from_matrix(X[:3, :3]).as_quat().round(6).tolist(),
                    "marker_in_wbase_xyz_m": B[:3, 3].round(6).tolist(),
                    "rms_px": float(np.sqrt(np.mean(res ** 2))), "self_calib": a.self_calib,
                    "n_images": len(data)}, open(a.out, "w"), sort_keys=False)
    print(f"saved {a.out}")


if __name__ == "__main__":
    main()
