#!/usr/bin/env python3
"""Publish a detected 3D target point from an IDS Nion camera.

This executable is the 3D target publisher for the piglet-tracking
pipeline.  The IDS Nion camera is mounted on the robot flange and
provides one intensity image and one 3D/depth image per acquisition.
For every complete frame, this module:

1. takes the newest intensity and depth images of the camera from
   shared memory (``ids_shm``; its producer service owns the camera);
2. undistorts both with the factory calibration of the camera (also
   from ``ids_shm``), so both images use the same undistorted pixel
   grid, and converts the depth to Z along the optical axis: the camera
   (``Scan3dOutputMode`` UncalibratedC, the only one it offers,
   component "Range") gives the distance along each pixel's viewing
   ray, Z = range / sqrt(1 + x^2 + y^2) with x, y the normalised pixel
   coordinates (taken as Z before 22.12.2026: points far from the image
   centre came out up to ~70 mm too far away);
3. runs RTMDet on the intensity image and selects the highest-scoring
   detection;
4. runs RTMPose on that detection and selects the configured keypoint
   (``neck`` by default);
5. averages valid depth samples inside ``--radius`` pixels around the
   keypoint;
6. back-projects the pixel and depth value into the camera optical
   frame using the pinhole model and the camera matrix of the factory
   calibration;
7. optionally transforms the point with TF from ``camera_optical`` to
   ``wbase``;
8. publishes the result as ``custom_msgs/msg/TargetPoints`` (the neck,
   the nose and the ears of the same detection, and whether a hand or
   a gripper was detected in the same frame).

The default output is the ROS 2 topic ``/target_point_3d``.
Coordinates are in metres.  In the default ``wbase`` mode the message
frame is ``wbase`` and the point can be consumed by
``ruckig/follow_target.py``.  This
node only detects and publishes points; it does not command the robot
by itself.

The same message also carries the ``nose`` keypoint of the same
detection (``nose``, ``nose_valid``), if it is above ``--conf-thr``
and has enough valid depth; it is calculated exactly like the target
point (its own depth within ``--radius``, ``--min-pixels``, depth
range, offset, TF): the orientation target -> nose of
the piglet for ``ruckig/follow_target_head_orientation.py``.  The ears
(``left_ear``, ``right_ear`` with ``*_valid``) are calculated the same
way; ``hand_detected`` / ``gripper_detected`` are true if the detector
found a box of that class (score >= ``--det-thr``) in the same frame.
A frame with a hand but without a usable neck is published too
(``neck_valid`` false, ``hand_detected`` true): the followers brake
for the hand (safety, ``ruckig/follow_target.py``).

Coordinate conventions
----------------------
``camera_optical`` follows the usual optical-camera convention: X
points right, Y points down and Z points forward along the optical
axis.  The point is first calculated in this frame.  In the default
mode, TF performs the conversion ``wbase <- camera_optical`` using the
transform at the time of the frame (see Timing below).  The transform
includes the current robot pose and the camera hand-eye calibration,
so the camera MoveIt/robot description must be running.

Use ``--frame camera_optical`` when TF or the robot description is
unavailable.  In that mode the raw camera-frame point is published and
no TF lookup is done.

Dependencies
------------
Python standard library:
    ``argparse``, ``os``, ``sys`` and ``time``.

Python packages:
    * ``numpy`` for image, depth and coordinate calculations;
    * ``opencv-python`` / ``cv2`` for image conversion, visualization
      and the optional debug GUI;
    * ``PyYAML`` / ``yaml`` for loading the depth offset;
    * ``ids-shm`` for the frames and the factory calibration of the
      camera from shared memory (``PrimarySubscriber``);
    * ``onnxruntime-gpu`` for the ONNX models, used through
      ``OnnxRTMDet`` and ``OnnxRTMPose`` in ``lib/`` next to this
      script.

ROS 2 dependencies:
    * ROS 2 Jazzy (``rclpy``; Python 3.12 is required by the Jazzy
      installation);
    * ``tf2_ros`` for the camera-to-robot transform;
    * the sourced workspace containing ``custom_msgs/msg/TargetPoints``.

System and project prerequisites:
    * the ids_shm producer service of the camera must be running
      (``ids_shm_cam<idx>.service``, idx = the line of the camera in
      the register ``cameras.register`` of ``config.yaml``); it opens
      the camera and sets its user set, exposure time and confidence
      threshold (ids_shm configuration);
    * only one program at a time can read the camera this way
      (``tools/capture_3d_frames.py`` and ``tools/depth_offset_check.py``
      read it too);
    * the detector and pose ONNX files, including their matching JSON
      configuration files when required by the model implementation;
    * a ROS 2 workspace with ``custom_msgs`` built and sourced;
    * for the default ``wbase`` output, the camera MoveIt
      configuration must publish a valid ``wbase -> camera_optical``
      TF chain.

Environment and startup
-----------------------
Run this script with the uv environment of the repo
(``../pyproject.toml``: ``onnxruntime-gpu``, ``opencv-python``,
``numpy``, ``ids-shm``, ...) from any directory; ``rclpy`` /
``custom_msgs`` come from the sourced ROS/workspace environments.
Once after cloning: ``cd ~/NeuroStun && uv sync``::

    source /opt/ros/jazzy/setup.bash
    source ~/ws_fanuc/install/setup.bash
    uv run --project ~/NeuroStun \
        python ~/NeuroStun/ids_publishers/ids_3d_target_pub.py --help

The complete startup sequence for publishing points in ``wbase`` is:

1. Start the ROS 2 environment and the camera MoveIt configuration.  Use
   ``motion_control:=0`` for observation only::

       source /opt/ros/jazzy/setup.bash
       source ~/ws_fanuc/install/setup.bash
       ros2 launch fanuc_lrmate200id_camera_wall_moveit_config \
           lrmate200id_camera_wall_moveit.launch.py motion_control:=0

2. In a second terminal, source the same ROS environments and start this
   publisher (the models in ``models/`` are the default).  Stop any
   other program reading the 3D camera first::

       source /opt/ros/jazzy/setup.bash
       source ~/ws_fanuc/install/setup.bash
       uv run --project ~/NeuroStun \
           python ~/NeuroStun/ids_publishers/ids_3d_target_pub.py \
           --device cuda --debug --gui

3. Verify the published message in a third terminal::

       source /opt/ros/jazzy/setup.bash
       source ~/ws_fanuc/install/setup.bash
       ros2 topic info /target_point_3d
       ros2 topic echo /target_point_3d --field point

To inspect the camera and inference without the robot or TF, replace the
publisher command's frame selection with::

    --frame camera_optical

The optional ``--gui`` window shows the intensity image, the head box
(green, the followed class), the boxes of the other classes (hand cyan,
gripper light grey, thin: never followed), all keypoints, the selected keypoint, the depth sampling circle and the
reason why a frame was published or skipped.  Press ``q`` or ``Esc`` to
stop it.  A GUI requires a graphical display and is not suitable for a
plain SSH session.

Command-line options
--------------------
* ``--det-model`` and ``--pose-model`` select the RTMDet and RTMPose
  ONNX files; ``--det-config`` and ``--pose-config`` select their JSON
  configurations (default: the ``.json`` with the same name next to the
  model).
* ``--serial`` selects the camera; its index is looked up in the
  camera register (default: ``cameras.flange_3d.serial`` in
  ``config.yaml``).
* ``--depth-min`` and ``--depth-max`` define the accepted depth range in
  mm (defaults: ``cameras.flange_3d.depth_range_mm`` in
  ``config.yaml``, 50 and 750; 50 so the neck is still measured with
  the camera 10 cm above it).  Invalid or out-of-range samples are
  discarded.
* ``--depth-offset`` adds a fixed correction in mm to every accepted
  depth value (default: ``depth_offset_mm`` from
  ``flange_3d/depth_offset.yaml`` of the calibration folder, 0 since the
  range -> Z conversion of 22.12.2026; -21 before compensated it in the
  image centre only).
* ``-d`` / ``--device`` accepts ``cuda`` (GPU), ``auto`` (tries
  TensorRT first, which is not installed, then CUDA), ``tensorrt`` or
  ``cpu`` (default: ``detection.device`` in ``config.yaml``).
* ``--det-thr`` is the minimum detector score and
  ``--det-iou`` the NMS IoU threshold (default: value from the model
  JSON, else 0.65).
* ``--conf-thr`` is the minimum raw SimCC score of the keypoint.
  Both defaults come from ``detection.min_scores_3d`` in
  ``config.yaml`` (0.4, 0.4).
* Both score thresholds are higher than the model's recommended 0.3:
  at 0.3 the 3D camera sometimes took the table for the piglet,
  published that point and ``follow_target.py`` stopped there.  Raise
  them if wrong detections are still published (the 2D publisher
  uses 0.6 / 0.5, there the tail was sometimes taken for the head),
  lower them towards 0.3 if real detections are lost;
  ``--gui --debug`` shows the scores of every detection.
* ``-k`` / ``--keypoint`` selects the target keypoint by name or
  numeric index (default: ``detection.target_keypoint`` in
  ``config.yaml``).
* ``-r`` / ``--radius`` is the depth averaging radius in pixels
  (default: 3); ``--min-pixels`` is the minimum number of valid depth
  samples (default: 5).
* ``--topic`` changes the output topic (default: ``target_point_3d``).
* ``--frame`` selects ``wbase`` (default, via TF) or ``camera_optical``.
* Timing: the message stamp and the TF lookup use the capture time of
  the frame, measured by the camera (IDS SystemTimestamp_ns, PC clock;
  ``capture_ns`` of the ids_shm frame metadata), so the camera pose is
  the one of the moment the picture was taken, whatever the transfer
  and the inference take.
* ``--debug`` prints detection, depth and timing information per frame.
* ``--gui`` opens the inference window described above.
* ``--record-raw [DIR]`` saves every frame exactly as the models get
  it (clean, JPEG) with the predictions (all detections, the
  keypoints of the best one, what was published) as JSONL and
  COCO keypoints into ``DIR/raw_3d_<date>_<time>/`` (default DIR:
  ``paths.logs`` in ``config.yaml``)
  (``lib/raw_recorder.py``; ~100 KB per frame, ~1.8 GB per 10 min).

Operational notes
-----------------
* The script starts but no frame comes (black ``--gui`` window, empty
  ``--record-raw`` folders): the ``ids_shm`` version of NeuroStun
  (``pyproject.toml``) differs from the one the producer services run
  (``/opt/ids_shm/venv``); set the same wheel in ``pyproject.toml``,
  then ``uv lock && uv sync`` (``ids_publishers/README.md``, Setup).
* ``rclpy`` from ROS 2 Jazzy requires Python 3.12.  The separate IDS
  camera utilities may use another Python version; do not mix their
  environments.
* ``ModuleNotFoundError`` for ``onnxruntime`` / ``cv2``: the script was
  not started with ``uv run --project ~/NeuroStun``.
* If the script waits for the FIFO or gets no frames, check that the
  producer service of the camera is running (``systemctl status
  ids_shm_cam<idx>``) and the serial number in ``config.yaml``.  If
  frames arrive but no points are published, inspect the ``--gui``
  overlay, the detector/keypoint confidence and the depth range.
* A TF error in ``wbase`` mode normally means that the camera MoveIt
  launch is not running, the frame names differ, or the requested
  timestamp is outside the available TF history.
  ``--frame camera_optical`` isolates camera and inference problems
  from TF problems.
* ``Ctrl+C`` stops the subscriber and shuts down the ROS 2 node; the
  camera keeps running in the producer service.
"""

import argparse
from argparse import RawTextHelpFormatter
import os
import sys
import threading
import time

import cv2
import numpy as np
import yaml

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros

from custom_msgs.msg import TargetPoints

from lib.gui_recorder import GuiRecorder
from lib.raw_recorder import RawRecorder

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))   # repo root
from cell_config import CONFIG, path as config_path  # noqa: E402  (config.yaml)

from ids_shm.api.register import load_device_register_csv
from ids_shm.api.subscribers import PrimarySubscriber

DETECTION = CONFIG["detection"]                                   # config.yaml: detection
DEFAULT_DET_MODEL = config_path(DETECTION["detector_3d"])          # one model pair per camera type
DEFAULT_POSE_MODEL = config_path(DETECTION["keypoints_3d"])
TARGET_CLASS = DETECTION["target_class"]   # only boxes of this detector class are followed (3D also: hand, gripper)
DEFAULT_DEVICE = DETECTION["device"]
DEFAULT_DET_THR, DEFAULT_CONF_THR = DETECTION["min_scores_3d"]
DEFAULT_KEYPOINT = DETECTION["target_keypoint"]
NOSE_KEYPOINT = DETECTION["nose_keypoint"]   # sent in the same message (TargetPoints.nose): orientation neck -> nose
EAR_KEYPOINTS = ("left_ear", "right_ear")     # sent in the same message (TargetPoints.left_ear / right_ear)
DEBUG_DIR = config_path(CONFIG["paths"]["logs"])                  # config.yaml: paths
CALIB_DIR = os.path.join(config_path(CONFIG["paths"]["calibration"]), "flange_3d")
DEPTH_OFFSET_FILE = os.path.join(CALIB_DIR, "depth_offset.yaml")
CAMERA_REGISTER = config_path(CONFIG["cameras"]["register"])      # config.yaml: index -> serial (ids_shm)
FLANGE_3D = CONFIG["cameras"]["flange_3d"]                        # config.yaml: cameras.flange_3d
DEFAULT_SERIAL = str(FLANGE_3D["serial"])                         # IDS Nion on the flange
DEFAULT_DEPTH_MIN, DEFAULT_DEPTH_MAX = (float(v) for v in FLANGE_3D["depth_range_mm"])


def argparser():
    """Parse the command-line options (models, camera, device,
    thresholds, keypoint, depth, output, debug, GUI) and return them.

    """
    parser = argparse.ArgumentParser(
        description="~~~~~~~~~~ RTMDet + RTMPose 3D Target Point Publisher ~~~~~~~~~~\n"
                    "Runs the ONNX RTMDet detector and the ONNX RTMPose model on "
                    "the intensity image of the\n3D camera on the flange, takes the "
                    "depth around the keypoint and publishes 1 target point\nin wbase "
                    "(TF of the camera MoveIt config).",
        formatter_class=RawTextHelpFormatter
    )
    models = parser.add_argument_group('model arguments')
    camera = parser.add_argument_group('camera arguments')
    optional = parser.add_argument_group('optional arguments')

    models.add_argument(
        "--det-model",
        help=f"path to the RTMDet .onnx model\n(default: {DEFAULT_DET_MODEL})",
        default=DEFAULT_DET_MODEL
    )
    models.add_argument(
        "--det-config",
        help="path to the RTMDet config .json\n"
             "(default: .json with the same name next to --det-model)",
        default=None
    )
    models.add_argument(
        "--pose-model",
        help=f"path to the RTMPose .onnx model\n(default: {DEFAULT_POSE_MODEL})",
        default=DEFAULT_POSE_MODEL
    )
    models.add_argument(
        "--pose-config",
        help="path to the RTMPose config .json\n"
             "(default: .json with the same name next to --pose-model)",
        default=None
    )

    camera.add_argument(
        "--serial",
        help=f"serial number of the 3D camera, looked up in the camera register\n"
             f"{CAMERA_REGISTER} (default: {DEFAULT_SERIAL})",
        default=DEFAULT_SERIAL
    )
    camera.add_argument(
        "--depth-min",
        type=float,
        help=f"ignore depth values below this (default: {DEFAULT_DEPTH_MIN:g} [mm]; 50 so the\n"
             "neck is still measured with the camera 10 cm above it)",
        default=DEFAULT_DEPTH_MIN
    )
    camera.add_argument(
        "--depth-max",
        type=float,
        help=f"ignore depth values above this (default: {DEFAULT_DEPTH_MAX:g} [mm])",
        default=DEFAULT_DEPTH_MAX
    )
    camera.add_argument(
        "--depth-offset",
        type=float,
        help="added to every depth value (default: depth_offset_mm from\n"
             f"{DEPTH_OFFSET_FILE} [mm])",
        default=None
    )

    optional.add_argument(
        "-d", "--device",
        help=f"inference device (default: {DEFAULT_DEVICE})",
        default=DEFAULT_DEVICE,
        choices=["auto", "cuda", "tensorrt", "cpu"]
    )
    optional.add_argument(
        "--det-thr",
        type=float,
        help=f"min detector score (default: {DEFAULT_DET_THR:g}; higher than the model's 0.3 so\n"
             "neither the table nor the tail is taken for the head)",
        default=DEFAULT_DET_THR
    )
    optional.add_argument(
        "--det-iou",
        type=float,
        help="detector NMS IoU threshold (default: value from model JSON, else 0.65)",
        default=None
    )
    optional.add_argument(
        "--conf-thr",
        type=float,
        help=f"min raw SimCC score of the keypoint (default: {DEFAULT_CONF_THR:g})",
        default=DEFAULT_CONF_THR
    )
    optional.add_argument(
        "-k", "--keypoint",
        help=f"name or index of the keypoint used as target (default: {DEFAULT_KEYPOINT})",
        default=DEFAULT_KEYPOINT
    )
    optional.add_argument(
        "-r", "--radius",
        type=float,
        help="depth is averaged within this radius around the keypoint\n(default: 3 [px])",
        default=3.0
    )
    optional.add_argument(
        "--min-pixels",
        type=int,
        help="min valid depth pixels within --radius, else the frame is\nskipped (default: 5)",
        default=5
    )
    optional.add_argument(
        "--topic",
        help="output topic (default: target_point_3d)",
        default="target_point_3d"
    )
    optional.add_argument(
        "--frame",
        help="wbase (default): transformed with TF;\n"
             "camera_optical: raw camera point, no TF needed",
        default="wbase",
        choices=["wbase", "camera_optical"]
    )
    optional.add_argument(
        "--debug",
        action="store_true",
        help="debug mode - show e.g.: inference time, detection and depth"
    )
    optional.add_argument(
        "--gui",
        action="store_true",
        help="show a window with the inference (box, keypoints, depth circle,\n"
             "published point); q or Esc closes it"
    )
    optional.add_argument(
        "--record-gui",
        nargs="?",
        const=DEBUG_DIR,
        default=None,
        metavar="DIR",
        help="save the GUI images (also without --gui) as MP4 + CSV with the time\n"
             f"of every frame into DIR (default: {DEBUG_DIR}); for\n"
             "debug/make_video.py --gui3d"
    )
    optional.add_argument(
        "--record-raw",
        nargs="?",
        const=DEBUG_DIR,
        default=None,
        metavar="DIR",
        help="save every frame as the models get it (clean, JPEG) with the\n"
             "predictions (JSONL + COCO keypoints) into DIR/raw_3d_<date>_<time>\n"
             f"(default DIR: {DEBUG_DIR})"
    )

    return parser.parse_args()


# --------------------------------------------------------------------------
# models (lib/, same as ids_2d_target_pub.py)
# --------------------------------------------------------------------------
def load_models(args):
    """Create and return (OnnxRTMDet, OnnxRTMPose) from the model files
    in args.

    """
    from lib.onnx_rtmdet_model import OnnxRTMDet
    from lib.onnx_rtmpose_model import OnnxRTMPose
    det = OnnxRTMDet(args.det_model, device=args.device, score_threshold=args.det_thr,
                     iou_threshold=args.det_iou, config_path=args.det_config)
    pose = OnnxRTMPose(args.pose_model, device=args.device, config_path=args.pose_config)
    return det, pose


def resolve_keypoint(pose, keypoint):
    """Return (index, name) of a keypoint given by name or index; raise
    ValueError if unknown or out of range.

    """
    # keypoint name or index -> index, from the pose config (same as ids_2d_target_pub.py)
    names = pose.settings.get("keypoint_names") or {}
    if isinstance(names, list):
        names = {str(i): n for i, n in enumerate(names)}
    if str(keypoint).isdigit():
        idx = int(keypoint)
    else:
        lookup = {n: int(i) for i, n in names.items()}
        if keypoint not in lookup:
            raise ValueError(f"keypoint '{keypoint}' not in model keypoints {names}")
        idx = lookup[keypoint]
    num = pose.settings.get("num_keypoints")
    if num is not None and not 0 <= idx < int(num):
        raise ValueError(f"keypoint index {idx} out of range (model has {num})")
    return idx, names.get(str(idx), f"kp{idx}")


def keypoint_names(pose, n):
    """Return the list of the `n` keypoint names from the pose
    config.

    """
    # names of all n keypoints from the pose config (kp<i> if missing)
    names = pose.settings.get("keypoint_names") or {}
    if isinstance(names, list):
        names = {str(i): nm for i, nm in enumerate(names)}
    return [names.get(str(i), f"kp{i}") for i in range(n)]


def detect_keypoints(det, pose, bgr, target):
    """Run RTMDet + RTMPose on one BGR image and return (keypoints
    N x (u, v, conf) in px, best target box, target boxes, other boxes)
    or (None, None, target boxes, other boxes).
    Only boxes of the detector class index `target` (TARGET_CLASS) are
    used: the 3D detector also finds hand and gripper, which must never
    become the target.

    """
    detections = det.predict(bgr)              # rows x1 y1 x2 y2 score class, sorted by score, descending
    heads = detections[detections[:, 5] == target] if len(detections) else detections
    others = detections[detections[:, 5] != target] if len(detections) else detections
    if not len(heads):
        return None, None, heads, others
    best = heads[0]
    kpts = np.asarray(pose.predict(bgr, bbox=best[:4]), dtype=np.float64)
    return kpts, best, heads, others


# --------------------------------------------------------------------------
# depth -> 3D
# --------------------------------------------------------------------------
def depth_around(depth_mm, u, v, radius, lo, hi):
    """Average the finite depth values in [lo, hi] mm within a disk of
    `radius` px around pixel (u, v).

    return
        (mean depth in mm or None, number of valid pixels, number of
        pixels in the disk).

    """
    # mean of the valid depth values (mm) within `radius` px of (u, v); returns (mean or None, n valid, n total)
    h, w = depth_mm.shape
    r = int(np.ceil(radius))
    u0, v0 = int(round(u)), int(round(v))
    x0, x1, y0, y1 = max(u0 - r, 0), min(u0 + r + 1, w), max(v0 - r, 0), min(v0 + r + 1, h)
    if x0 >= x1 or y0 >= y1:
        return None, 0, 0
    yy, xx = np.mgrid[y0:y1, x0:x1]
    disk = (xx - u0) ** 2 + (yy - v0) ** 2 <= radius ** 2
    vals = depth_mm[y0:y1, x0:x1][disk]
    good = vals[np.isfinite(vals) & (vals >= lo) & (vals <= hi)]
    return (float(good.mean()) if good.size else None), int(good.size), int(vals.size)


def pixel_to_camera(u, v, z_m, K):
    """Back-project pixel (u, v) at depth `z_m` (m) with camera matrix
    `K` to a 3D point (m) in the optical frame.

    """
    # pinhole back-projection, undistorted image: optical frame Z forward, X right, Y down
    return np.array([(u - K[0, 2]) * z_m / K[0, 0], (v - K[1, 2]) * z_m / K[1, 1], z_m])


def quat_matrix(q):
    """Return the 3x3 rotation matrix of a quaternion message `q`
    (x, y, z, w).

    """
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# --------------------------------------------------------------------------
# camera (frames from ids_shm; the producer service owns the camera)
# --------------------------------------------------------------------------
class ShmCamera:
    """Newest frame of the 3D camera from shared memory (ids_shm),
    intensity and depth undistorted with the factory calibration of
    the camera, the depth converted from the distance along each
    pixel's ray (the camera's "Range") to Z along the optical axis.

    """

    def __init__(self, serial, register=CAMERA_REGISTER):
        """Find the camera with serial number `serial` in the ids_shm
        camera register and subscribe to its frames.  Blocks until the
        producer service of the camera is there.

        serial
            serial number of the camera (str)
        register
            path of the ids_shm camera register (cameras.csv)

        """
        cams = [c for c in load_device_register_csv(register)
                if str(c.serial) == str(serial)]
        if not cams:
            raise RuntimeError(f"camera {serial} is not in {register}")
        self.index = cams[0].idx
        self._new = threading.Condition()
        self._frame = None
        self.sub = PrimarySubscriber(self.index, self._on_frame)
        self.sub.start()
        c = self.sub.calibration
        if c is None:
            self.sub.stop()
            raise RuntimeError(f"camera {serial}: no factory calibration "
                               "in shared memory (not a 3D camera?)")
        self.K = np.array([[c.fx, 0.0, c.cx], [0.0, c.fy, c.cy],
                           [0.0, 0.0, 1.0]])
        # IDS order: radial k1..k6, tangential p1 p2, prism s1..s4,
        # tilt tx ty; OpenCV: k1 k2 p1 p2 k3 k4 k5 k6 s1..s4 tx ty
        d = list(c.dist_coeffs)
        dist = np.array(d[0:2] + d[6:8] + d[2:6] + d[8:14])
        # undistorted image with the same camera matrix K (nearest
        # neighbour: no depth mixing at edges)
        self.maps = cv2.initUndistortRectifyMap(
            self.K, dist, None, self.K, (c.width, c.height), cv2.CV_32FC1)
        self.scale, self.offset = c.depth_scale, c.depth_offset
        self.valid = (c.min_valid, c.max_valid)
        # the camera (UncalibratedC, component "Range") gives the distance along the ray of each pixel; Z along the
        # optical axis = range / sqrt(1 + x^2 + y^2), x, y = normalised coordinates of the undistorted pixel. Taken as
        # Z before: up to ~70 mm too far at the image edge, the piglet's neck ~60 mm too low (22.12.2026)
        u, v = np.meshgrid(np.arange(c.width, dtype=np.float32), np.arange(c.height, dtype=np.float32))
        self.range_to_z = 1.0 / np.sqrt(1.0 + ((u - c.cx) / c.fx) ** 2 + ((v - c.cy) / c.fy) ** 2)

    def _on_frame(self, imgs, meta):
        """Keep a copy of the newest frame (runs in the subscriber
        thread; the images are views into shared memory).

        """
        with self._new:
            self._frame = (imgs[0].copy(), imgs[1].copy(), meta.capture_ns)
            self._new.notify()

    def grab(self, timeout_ms=5000, colormap=True):
        """Wait for a frame newer than the last one returned.

        timeout_ms
            longest wait in ms
        colormap
            True: intensity after cv2.applyColorMap (COLORMAP_PINK,
            3-channel uint8, what the models get); False: grey uint8

        return
            (intensity, depth = Z along the optical axis in mm float32
            with NaN = invalid, info
            with capture_ns = capture time of the frame, PC clock), or
            None if no frame came within timeout_ms

        """
        with self._new:
            if not self._new.wait_for(lambda: self._frame is not None,
                                      timeout_ms / 1000.0):
                print(f"no frame for {timeout_ms / 1000.0:g} s (producer "
                      f"service ids_shm_cam{self.index} running?)")
                return None
            inten, raw, capture_ns = self._frame
            self._frame = None
        depth = raw.astype(np.float32) * self.scale + self.offset
        depth[(raw < self.valid[0]) | (raw > self.valid[1])] = np.nan
        inten = cv2.remap(inten, *self.maps, cv2.INTER_NEAREST)
        depth = cv2.remap(depth, *self.maps, cv2.INTER_NEAREST,
                          borderMode=cv2.BORDER_CONSTANT,
                          borderValue=float("nan"))
        depth *= self.range_to_z                         # range along the ray -> Z (NaN stays NaN)
        if colormap:
            inten = cv2.applyColorMap(inten, cv2.COLORMAP_PINK)
        return inten, depth, {"capture_ns": int(capture_ns)}

    def close(self):
        """Stop the subscriber (the camera keeps running in the
        producer service).

        """
        self.sub.stop()


def to_bgr(intensity):
    """Convert an image to 8-bit 3-channel BGR (min-max scale non-uint8,
    grey -> BGR); 3-channel uint8 is returned as is.

    """
    # models are trained on colour images: grey -> 3 channels; 16 bit -> 8 bit
    img = intensity
    if img.dtype != np.uint8:
        img = cv2.normalize(img.astype(np.float32), None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if img.ndim == 2 else img


# --------------------------------------------------------------------------
# ROS
# --------------------------------------------------------------------------
class TargetPublisher(Node):
    """ROS 2 node that publishes the target point and, for frame wbase,
    looks up the camera transform with TF.
    """

    def __init__(self, topic, frame, use_tf):
        """Create the TargetPoints publisher on `topic` with header
        frame `frame`; start a TF listener if `use_tf`.

        """
        super().__init__("ids_3d_target_publisher")
        self.pub = self.create_publisher(TargetPoints, topic, 10)
        self.frame = frame
        self.tf = None
        if use_tf:
            # its thread spins this node (TF). The main loop must never spin it as well: a second spinner took
            # the TF messages one per frame, TF fell seconds behind and the 3D points were computed with an old
            # camera pose
            self.tf = tf2_ros.Buffer(cache_time=Duration(seconds=10))
            self.listener = tf2_ros.TransformListener(self.tf, self, spin_thread=True)

    def camera_to_wbase(self, p_cam, stamp):
        """Transform point `p_cam` (m, camera_optical) to wbase with TF
        at time `stamp` (latest TF if extrapolation fails).

        """
        # TF wbase <- camera_optical at the frame time (newest one if that is not there yet)
        try:
            tr = self.tf.lookup_transform("wbase", "camera_optical", stamp, timeout=Duration(seconds=0.05))
        except tf2_ros.ExtrapolationException:
            tr = self.tf.lookup_transform("wbase", "camera_optical", Time())
        t, q = tr.transform.translation, tr.transform.rotation
        return quat_matrix(q) @ p_cam + [t.x, t.y, t.z]

    def publish(self, xyz, stamp, nose=None, ears=(None, None), hand=False, gripper=False):
        """Publish `xyz` (m) as TargetPoints with header stamp `stamp`
        (rclpy Time) and the current time as inference_stamp.
        `nose` and `ears` (left, right; m, same frame) go into the same
        message (*_valid = True); None: *_valid = False. `hand` /
        `gripper`: the detector found one in the same frame.

        """
        msg = TargetPoints()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.frame
        msg.inference_stamp = self.get_clock().now().to_msg()
        if xyz is not None:                                # None: only a hand / gripper, no neck (neck_valid False)
            msg.neck_valid = True
            msg.neck.x, msg.neck.y, msg.neck.z = (float(v) for v in xyz)
        if nose is not None:
            msg.nose_valid = True
            msg.nose.x, msg.nose.y, msg.nose.z = (float(v) for v in nose)
        for name, p in zip(("left_ear", "right_ear"), ears):
            if p is not None:
                setattr(msg, f"{name}_valid", True)
                pt = getattr(msg, name)
                pt.x, pt.y, pt.z = (float(v) for v in p)
        msg.hand_detected, msg.gripper_detected = bool(hand), bool(gripper)
        self.pub.publish(msg)


KPT_COLORS = [(255, 128, 0), (0, 200, 255), (255, 0, 255), (0, 255, 128), (128, 128, 255), (255, 255, 0)]  # BGR
WINDOW = "ids_3d_target_pub  (q = quit)"


def label(img, text, org, color, scale=0.6):
    """Draw `text` at pixel `org` on `img` with a black background
    box.

    """
    # text with a dark background, readable on the bright / dark IR image
    (w, h), b = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    x, y = int(org[0]), int(org[1])
    cv2.rectangle(img, (x - 2, y - h - 4), (x + w + 2, y + b), (0, 0, 0), -1)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


OTHER_COLORS = {"hand": (255, 255, 0), "gripper": (220, 220, 220)}   # BGR: hand cyan, gripper light grey


def draw(bgr, det, kpts, names, target_idx, conf_thr, radius, status, info, show=True, rec=None,
         others=(), classes=()):
    """Draw detection, keypoints, target marker and status lines; record
    it (rec), show it (show). `others`: boxes of the other detector
    classes (3D: hand, gripper; rows x1 y1 x2 y2 score class index,
    names in `classes`), drawn thin with their class name: never
    followed.
    Returns True if q or Esc was pressed in the window.

    """
    # intensity image + inference: detection box (score), every keypoint (name, score; below --conf-thr hollow),
    # the target keypoint with the depth averaging circle, status line (published point or why skipped)
    img = bgr.copy()
    for o in others:
        name = classes[int(o[5])] if int(o[5]) < len(classes) else f"class {int(o[5])}"
        col = OTHER_COLORS.get(name, (255, 0, 255))
        x0, y0, x1, y1 = (int(v) for v in o[:4])
        cv2.rectangle(img, (x0, y0), (x1, y1), col, 1)
        label(img, f"{name} {float(o[4]):.2f}", (x0 + 4, min(y1 - 6, img.shape[0] - 6)), col)
    if det is not None:
        x0, y0, x1, y1 = (int(v) for v in det[:4])
        cv2.rectangle(img, (x0, y0), (x1, y1), (0, 255, 0), 2)
        label(img, f"{TARGET_CLASS} {float(det[4]):.2f}", (x0, max(y0 - 6, 16)), (0, 255, 0))
    if kpts is not None:
        for i, (u, v, c) in enumerate(kpts):
            if not np.isfinite([u, v, c]).all():
                continue
            col = KPT_COLORS[i % len(KPT_COLORS)]
            p = (int(round(u)), int(round(v)))
            cv2.circle(img, p, 6, col, -1 if c >= conf_thr else 2, cv2.LINE_AA)
            label(img, f"{names[i]} {c:.2f}", (p[0] + 9, p[1] - 9), col, 0.5)
        u, v, c = kpts[target_idx]
        if np.isfinite([u, v]).all():
            p = (int(round(u)), int(round(v)))
            cv2.drawMarker(img, p, (0, 0, 255), cv2.MARKER_CROSS, 28, 2)
            cv2.circle(img, p, max(int(round(radius)), 1), (0, 0, 255), 1)       # depth pixels
            cv2.circle(img, p, 14, (0, 0, 255), 1, cv2.LINE_AA)                  # visible ring around it
    label(img, info, (10, 24), (255, 255, 255))
    label(img, status, (10, 50), (0, 255, 255))
    if rec is not None:
        rec.write(img)
    if not show:
        return False
    cv2.imshow(WINDOW, img)
    return (cv2.waitKey(1) & 0xFF) in (ord("q"), 27)


def main(args):
    """Load the models, subscribe to the camera and publish one
    target point per valid frame until Ctrl+C (or q in the GUI).
    Per frame: detect the keypoints, average the depth around the
    target keypoint, back-project it to camera_optical and (for
    --frame wbase) transform it with TF and publish it.

    """
    if args.depth_offset is None:
        with open(DEPTH_OFFSET_FILE) as f:
            args.depth_offset = float(yaml.safe_load(f)["depth_offset_mm"])
    det, pose = load_models(args)
    if TARGET_CLASS not in det.classes:
        sys.exit(f"detector {args.det_model} has no class '{TARGET_CLASS}' (detection.target_class): {det.classes}")
    target = det.classes.index(TARGET_CLASS)              # only these boxes are followed (3D: also hand, gripper)
    kpt_idx, kpt_name = resolve_keypoint(pose, args.keypoint)
    try:
        nose_idx = resolve_keypoint(pose, NOSE_KEYPOINT)[0]
    except ValueError:
        nose_idx = None                                    # model without a nose: nose_valid always False
    ear_idx = []
    for name in EAR_KEYPOINTS:
        try:
            ear_idx.append(resolve_keypoint(pose, name)[0])
        except ValueError:
            ear_idx.append(None)                           # model without this ear: *_valid always False
    names = None
    rec = GuiRecorder(args.record_gui, "3d") if args.record_gui else None
    raw = None
    if args.record_raw:
        n_kpts = len(pose.settings.get("keypoint_names") or {}) or int(pose.settings.get("num_keypoints", 0))
        raw = RawRecorder(args.record_raw, TARGET_CLASS, keypoint_names(pose, n_kpts),
                          pose.settings.get("skeleton", []), args.conf_thr)
    if args.gui:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)                               # resizable
    print(f"RTMDet input {det.input_size}, classes {det.classes} (followed: {TARGET_CLASS}); RTMPose input {pose.input_size}")
    print(f"keypoint {kpt_idx} ({kpt_name}); depth = mean within {args.radius:g} px, "
          f"{args.depth_min:g}..{args.depth_max:g} mm, offset {args.depth_offset:+g} mm")

    rclpy.init()
    node = TargetPublisher(args.topic, args.frame, use_tf=args.frame == "wbase")
    cam = ShmCamera(args.serial)
    K = cam.K                                               # factory calibration of the camera (ids_shm)
    print(f"camera {args.serial} (ids_shm index {cam.index}): fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} "
          f"cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}; publishing /{args.topic.lstrip('/')} in {args.frame} "
          "(Ctrl+C = stop)")
    checked_size = False
    t_last = None
    try:
        while rclpy.ok():
            frame = cam.grab()                             # intensity with COLORMAP_PINK: what the models get
            if frame is None:
                continue
            inten, depth, finfo = frame
            # depth += np.float32(DEPTH_Z_OFFSET_MM)

            # the capture time of the frame (camera, PC clock) is the message stamp and the TF time: the camera pose
            # of the moment the picture was taken
            stamp = Time(nanoseconds=finfo["capture_ns"])
            if not checked_size:
                print(f"intensity {inten.shape} {inten.dtype}, depth {depth.shape} {depth.dtype}")
                if inten.shape[:2] != depth.shape[:2]:
                    sys.exit("intensity and depth have different sizes: pixel (u, v) is not the same point")
                checked_size = True

            t0 = time.perf_counter()
            bgr = to_bgr(inten)
            kpts, best, dets, others = detect_keypoints(det, pose, bgr, target)

            t_inf = (time.perf_counter() - t0) * 1000
            kpt = None if kpts is None else kpts[kpt_idx]
            if kpts is not None and names is None:
                names = keypoint_names(pose, len(kpts))
            text, why = "", None
            if kpt is None:
                why = "no detection"
            else:
                u, v, conf = (float(x) for x in kpt)
                if not np.isfinite([u, v, conf]).all() or conf < args.conf_thr:
                    why = f"keypoint conf {conf:.2f} < {args.conf_thr}"
                else:
                    z_mm, n, n_all = depth_around(depth, u, v, args.radius, args.depth_min, args.depth_max)

                    if z_mm is None or n < args.min_pixels:
                        why = f"only {n}/{n_all} valid depth pixels around ({u:.0f}, {v:.0f})"
                    else:
                        p_cam = pixel_to_camera(u, v, (z_mm + args.depth_offset) / 1000.0, K)
                        def other_point(idx):
                            # TargetPoints.nose / ears: calculated exactly like the neck (its own depth within
                            # --radius px, --min-pixels, --depth-min/-max, --depth-offset, TF); None if not valid
                            if idx is None:
                                return None
                            uo, vo, co = (float(c) for c in kpts[idx])
                            if not np.isfinite([uo, vo, co]).all() or co < args.conf_thr:
                                return None
                            zo, no_, _ = depth_around(depth, uo, vo, args.radius, args.depth_min, args.depth_max)
                            if zo is None or no_ < args.min_pixels:
                                return None
                            p_o = pixel_to_camera(uo, vo, (zo + args.depth_offset) / 1000.0, K)
                            return p_o if node.tf is None else node.camera_to_wbase(p_o, stamp)

                        try:
                            xyz = p_cam if node.tf is None else node.camera_to_wbase(p_cam, stamp)
                            nose_xyz = other_point(nose_idx)
                            ears_xyz = tuple(other_point(i) for i in ear_idx)
                        except tf2_ros.TransformException as e:
                            why = f"no TF wbase <- camera_optical (camera MoveIt config running?): {e}"
                        else:
                            other_names = {det.classes[int(d[5])] for d in others}
                            node.publish(xyz, stamp, nose_xyz, ears_xyz,     # neck, nose, ears in one message
                                         hand="hand" in other_names, gripper="gripper" in other_names)
                            text = f"{kpt_name} ({u:.0f}, {v:.0f}) depth {z_mm:.0f} mm ({n} px)"
                            print(f"published /{args.topic.lstrip('/')} ({args.frame}) "
                                  f"{xyz[0]:.3f} {xyz[1]:.3f} {xyz[2]:.3f} m | {text}"
                                  + (f" | det {best[4]:.2f} kpt {conf:.2f} inference {t_inf:.0f} ms"
                                     if args.debug else ""))
            if why and node is not None and any(det.classes[int(d[5])] == "hand" for d in others):
                # safety: the hand is reported also without a neck (neck_valid False): the followers stop
                node.publish(None, stamp, hand=True,
                             gripper=any(det.classes[int(d[5])] == "gripper" for d in others))
                why += " | hand: published (neck_valid false, hand_detected true)"
            if why:
                text = why
                if args.debug:
                    print(f"skip: {why} (inference {t_inf:.0f} ms)")
            if raw is not None:                             # clean frame + prediction
                raw.write(bgr, {
                    "capture_ns": int(finfo["capture_ns"]), "wall_time": time.time(),
                    "detections": [[float(c) for c in d[:5]] for d in dets],
                    "other_detections": [[float(c) for c in d[:5]] + [det.classes[int(d[5])]] for d in others],
                    "keypoints": None if kpts is None else [[float(c) for c in k] for k in kpts],
                    "published": not why, "why": why or "", "frame_id": args.frame,
                    "neck_xyz": None if why else [float(c) for c in xyz],
                    "nose_xyz": None if why or nose_xyz is None else [float(c) for c in nose_xyz]})
            if args.gui or rec is not None:
                now = time.perf_counter()
                fps = 1.0 / (now - t_last) if t_last else 0.0
                t_last = now
                info = f"{fps:4.1f} fps | inference {t_inf:3.0f} ms | target: {kpt_name}"
                status = (f"published /{args.topic.lstrip('/')} ({args.frame}) "
                          f"{xyz[0]:+.3f} {xyz[1]:+.3f} {xyz[2]:+.3f} m | {text}"
                          if not why else f"skip: {why}")
                if draw(bgr, best, kpts, names, kpt_idx, args.conf_thr, args.radius, status, info,
                        show=args.gui, rec=rec, others=others, classes=det.classes):
                    break
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        # results first: closing the camera can be interrupted by a second Ctrl+C
        if rec is not None:
            rec.close()
        if raw is not None:
            raw.close()
        cam.close()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main(argparser())
