#!/usr/bin/env python3
"""Publish a 2D-camera target point from RTMDet + RTMPose detections.

This executable is the 2D target publisher of the piglet-tracking
pipeline.  It reads synchronised frames from the stationary IDS RGB
cameras through shared memory (``ids_shm``), detects the animal and its
keypoints in each frame, and publishes **one** target point in the
robot world frame ``wbase`` per frame group.  For every synchronised
frame group, this module:

1. converts each camera frame from shared memory to a BGR image;
2. runs RTMDet on the image and selects the highest-scoring detection;
3. runs RTMPose on that detection and takes the configured keypoint
   (``neck`` by default);
4. discards the keypoint if it is not finite or its raw SimCC
   confidence is below ``--conf-thr``;
5. scores every remaining keypoint by its distance to the image centre
   (``center_score``: 1.0 in the centre, 0.0 in a corner) and selects
   the camera with the most centred keypoint;
6. casts a ray from that camera through the keypoint pixel (with the
   camera's intrinsics and distortion) and intersects it with the
   horizontal plane ``z = --plane-height`` in the camera's ArUco marker
   frame;
7. transforms the intersection from the marker frame into ``wbase``
   with the stored marker-to-robot-base transformation of that camera;
8. publishes the result as ``custom_msgs/msg/TargetPoints`` (the
   point, and the nose of the same camera).

The output topic is ``/target_point_2d`` with
``header.frame_id = "wbase"``.  Coordinates are in metres.
``header.stamp`` is the frame arrival time of the selected camera and
``inference_stamp`` is the time of publishing.  The point can be
consumed by ``ruckig/follow_target.py`` (default topic
``/target_point_2d``).  This node only detects and publishes points; it does
not command the robot by itself.

The same message also carries the ``nose`` keypoint of the selected
camera (``nose``, ``nose_valid``), if it is above ``--conf-thr``; it is
projected onto the same plane like the target point: the orientation
target -> nose of the piglet for
``ruckig/follow_target_head_orientation.py``.

Unlike ``ids_3d_target_pub.py`` this publisher measures no depth.  The
height of the target is assumed to be ``--plane-height`` above the
ArUco marker surface, so the X/Y accuracy depends on how well this
assumption holds.  No TF lookup is done; the transformation to
``wbase`` comes from the calibration files listed below.

Dependencies
------------
Python standard library:
    ``argparse``, ``os``, ``threading`` and ``time``.

Python packages (uv environment of the repo, ``../pyproject.toml``):
    * ``numpy`` for the keypoint checks and homogeneous transformations;
    * ``ids-shm`` (installed from ``/opt/ids_shm/ids_shm-*.whl``),
      providing ``load_device_register_csv``, ``MultiSubscriber`` and
      ``SyncedGroup`` for reading the synchronised camera frames from
      shared memory;
    * ``onnxruntime-gpu`` (CUDA / cuDNN) for running the ONNX models;
    * ``opencv-python`` for the ``--gui`` window and the image /
      projection helpers;
    * ``OnnxRTMDet``, ``OnnxRTMPose``, ``to_bgr``, ``pixel_to_plane``
      and ``center_score`` from ``lib/`` next to this script;
    * ``PyYAML`` for reading the calibration files.

ROS 2 dependencies:
    * ROS 2 Jazzy (``rclpy``; Python 3.12 is required by the Jazzy
      installation);
    * the sourced workspace containing ``custom_msgs/msg/TargetPoints``.

System and project prerequisites:
    * the IDS SHM producer services (``ids_shm_cam0.service``,
      ``ids_shm_cam1.service``, ...) must be running and writing the
      camera frames into shared memory;
    * the camera register (index -> serial number of every camera),
      ``cameras.register`` in ``config.yaml``
      (``/etc/ids-shm/cameras.csv``);
    * the following calibration files in ``ceiling_2d/`` of the
      calibration folder (``paths.calibration`` in ``config.yaml``,
      default ``camera_calibration/``):

      - ``cam_intrinsics.yaml``: camera matrix and distortion per camera
        serial;
      - ``marker_poses.yaml``: ArUco marker pose (``T_cam_marker``) per
        camera serial;
      - ``robo_base_transformations.yaml``: marker-to-``wbase``
        transformation per camera serial;
    * the RTMDet and RTMPose ONNX files with their JSON configurations
      (``detection`` in ``config.yaml``; the ``.onnx`` files are not
      tracked by git and must be copied there manually);
    * a ROS 2 workspace with ``custom_msgs`` built and sourced.

Environment and startup
-----------------------
Everything the script reads is in this repo: code (``lib/``), models
(``models/``) and calibration
(``NeuroStun/camera_calibration/ceiling_2d``).
The Python environment (``onnxruntime-gpu``, ``opencv-python``,
``ids-shm``, ...) is the uv project of the repo root (``../pyproject.toml``,
created once with ``cd ~/NeuroStun && uv sync``);
``uv run --project`` uses it from any directory.  ``rclpy`` and
``custom_msgs`` come from the sourced ROS environments::

    source /opt/ros/jazzy/setup.bash
    source ~/ws_fanuc/install/setup.bash
    uv run --project ~/NeuroStun python \
        ~/NeuroStun/ids_publishers/ids_2d_target_pub.py \
        --device cuda --debug --gui

The models in ``models/`` are the default; other ones with
``--det-model``, ``--pose-model`` (and their ``--*-config``).  Show all
options with ``--help``.

Verify the published message in a second terminal::

    source /opt/ros/jazzy/setup.bash
    source ~/ws_fanuc/install/setup.bash
    ros2 topic info /target_point_2d
    ros2 topic echo /target_point_2d --field point

Command-line options
--------------------
* ``--det-model`` and ``--pose-model`` select the RTMDet and RTMPose
  ONNX files; ``--det-config`` and ``--pose-config`` select their JSON
  configurations (default: the ``.json`` with the same name next to the
  model).
* ``-d`` / ``--device`` accepts ``cuda`` (default, GPU), ``auto``
  (tries TensorRT first, which is not installed, then CUDA),
  ``tensorrt`` or ``cpu``.
* ``--det-thr`` is the minimum detector score (default: 0.6) and
  ``--det-iou`` the NMS IoU threshold (default: value from the model
  JSON, else 0.65).
* ``--conf-thr`` is the minimum raw SimCC score of the keypoint.
  Both defaults come from ``detection.min_scores_2d`` in
  ``config.yaml`` (0.6, 0.5).  Both were raised from the model's 0.3 because the
  tail was sometimes detected as the head; ``--gui --debug`` shows the
  scores of every detection.
* ``-k`` / ``--keypoint`` selects the target keypoint by name or numeric
  index (default: ``detection.target_keypoint`` in ``config.yaml``).
* ``-z`` / ``--plane-height`` is the height of the projection plane
  above the ArUco marker surface in metres.  Default from
  ``config.yaml``: table height + target height - marker height
  (``table.height`` + ``detection.target_height`` -
  ``cameras.ceiling_2d.marker_height``; 0.640 + 0.22 - 0.955 =
  -0.095).  The marker frame of the calibration does not move with
  the table.
* ``--debug`` prints per-camera detections, keypoint confidences and the
  inference time.
* ``--gui`` opens a window with every camera image side by side:
  detection box with score (green), all keypoints (cyan), the target
  keypoint (red = above ``--conf-thr``, orange ring = below), the
  selected camera framed in red and the published ``wbase`` point in the
  bottom line.  ``q`` or ``Esc`` in the window stops the script.
* ``--show-xyz`` / ``--no-show-xyz`` switches the published ``x y z``
  (``wbase``, m), written large next to the keypoint of the selected
  camera in the GUI, on or off (default: on).
* ``--gui-rotate DEG [DEG ...]`` turns the camera images in the GUI and
  in ``--record-gui``, one angle per camera in camera order (cam 0,
  cam 1, ...): 0, 90, -90 or 180 deg, positive = counter-clockwise
  (default: ``cameras.ceiling_2d.gui_rotate_deg`` in ``config.yaml``).  Only the display: inference, projection and
  transformation use the original images.
* ``--record-raw [DIR]`` saves every frame of every camera clean,
  exactly as the models get it (JPEG), with the predictions, one folder
  per camera: ``DIR/raw_2d_cam<idx>_<date>_<time>/`` with ``images/``,
  ``predictions.jsonl`` (all detections, keypoints of the best one,
  whether this camera's point was published or why not: no detection,
  keypoint below ``--conf-thr``, another camera more centred) and
  ``predictions_coco.json`` (COCO keypoints, pre-labels to correct);
  as ``ids_3d_target_pub.py --record-raw`` (default DIR: ``paths.logs``
  of ``config.yaml``).

Operational notes
-----------------
* The script starts but no frame comes (black ``--gui`` window, empty
  ``--record-raw`` folders): the ``ids_shm`` version of NeuroStun
  (``pyproject.toml``) differs from the one the producer services run
  (``/opt/ids_shm/venv``); set the same wheel in ``pyproject.toml``,
  then ``uv lock && uv sync`` (``ids_publishers/README.md``, Setup).
* ``ModuleNotFoundError`` for ``onnxruntime`` / ``cv2`` / ``ids_shm``:
  the script was not started with
  ``uv run --project ~/NeuroStun``.
* ``ModuleNotFoundError: No module named 'rclpy'`` / ``custom_msgs``:
  the ROS environments are not sourced in this terminal.
* ``camera ...: not calibrated`` at the start: a camera serial from the
  camera register (``config.yaml``) is missing in the YAML files of
  ``camera_calibration/ceiling_2d/`` or still has their placeholder
  entry (all values 0); calibrate it (``camera_calibration/README.md``).
* ``[WARNING] no keypoint above threshold in any camera``: no camera
  delivered a valid keypoint; check the detection with ``--debug`` and
  ``--conf-thr``.
* ``[WARNING] ... ray does not hit the plane``: the ray through the
  keypoint is parallel to the plane or the plane lies behind the
  camera.
* ``Ctrl+C`` stops the shared-memory subscriber and shuts down the
  ROS 2 node.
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
from rclpy.node import Node
from rclpy.time import Time
from custom_msgs.msg import TargetPoints

from ids_shm.api.register import load_device_register_csv
from ids_shm.api.subscribers.multi import MultiSubscriber, SyncedGroup

import lib.shm_utils as shmu
from lib.cv_utils import pixel_to_plane, center_score
from lib.onnx_rtmdet_model import OnnxRTMDet
from lib.onnx_rtmpose_model import OnnxRTMPose
from lib.gui_recorder import GuiRecorder
from lib.raw_recorder import RawRecorder

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))   # repo root
from cell_config import CONFIG, path as config_path  # noqa: E402  (config.yaml)


DEBUG_DIR = config_path(CONFIG["paths"]["logs"])                  # config.yaml: paths
CALIB_DIR = os.path.join(config_path(CONFIG["paths"]["calibration"]), "ceiling_2d")
INTRINSICS_PATH = os.path.join(CALIB_DIR, "cam_intrinsics.yaml")
ARUCO_BASE_PATH = os.path.join(CALIB_DIR, "marker_poses.yaml")
ROBO_BASE_TRANSFORMATION_PATH = os.path.join(CALIB_DIR, "robo_base_transformations.yaml")
DETECTION = CONFIG["detection"]                                   # config.yaml: detection
DEFAULT_DET_MODEL = config_path(DETECTION["detector_2d"])          # one model pair per camera type
DEFAULT_POSE_MODEL = config_path(DETECTION["keypoints_2d"])
TARGET_CLASS = DETECTION["target_class"]   # only boxes of this detector class are followed (3D also: hand, gripper)
DEFAULT_DEVICE = DETECTION["device"]
DEFAULT_DET_THR, DEFAULT_CONF_THR = DETECTION["min_scores_2d"]
DEFAULT_KEYPOINT = DETECTION["target_keypoint"]
NOSE_KEYPOINT = DETECTION["nose_keypoint"]   # sent in the same message (TargetPoints.nose): orientation neck -> nose
CEILING_2D = CONFIG["cameras"]["ceiling_2d"]                      # config.yaml: cameras.ceiling_2d
CAMERA_REGISTER = config_path(CONFIG["cameras"]["register"])      # index -> serial of the cameras
# projection plane above the floor marker of the calibration (m): the target keypoint above the table
DEFAULT_PLANE_HEIGHT = round(CONFIG["table"]["height"] + DETECTION["target_height"]
                             - CEILING_2D["marker_height"], 6)
DEFAULT_GUI_ROTATE = list(CEILING_2D["gui_rotate_deg"])


def load_yaml(path):
    """Load a calibration YAML file (dict keyed by camera serial, as
    text also when a serial is written without quotes; empty file:
    empty dict).

    """
    with open(path, "r") as f:
        data = yaml.safe_load(f) or {}
    return {str(k): v for k, v in data.items()}


def load_intrinsics(path, serial):
    """Return (camera_matrix 3x3, distortion [k1, k2, p1, p2, k3]) of
    one camera serial; zeros if it has no entry (check_calibration()
    then stops the script).

    """
    cam = load_yaml(path).get(str(serial)) or {}
    cam_mtx = np.array(cam.get("CameraMatrix", np.zeros((3, 3))), dtype=np.float64)
    dist = np.array(cam.get("distortion", np.zeros(5)), dtype=np.float64).reshape(-1)
    return cam_mtx, dist


def check_calibration(serial, cam_mtx, markers, wbases):
    """Exit if camera `serial` has no entry or only the placeholder
    entry (all values 0) of the shipped YAML files in markers
    (marker_poses.yaml) or wbases (robo_base_transformations.yaml), or
    a placeholder camera matrix.

    """
    marker = (markers or {}).get(serial) or {}
    if not (np.any(cam_mtx) and np.any(marker.get("transform")) and np.any((wbases or {}).get(serial))):
        sys.exit(f"camera {serial}: not calibrated (no entry or placeholder values in {CALIB_DIR}); "
                 "see camera_calibration/README.md")


def resolve_keypoint(pose, keypoint):
    """Map a keypoint name or index to its index using the pose config.

    """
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


def argparser():
    """Parse the command-line options (models, device, thresholds,
    keypoint, plane height, debug) and return them.

    """
    parser = argparse.ArgumentParser(
        description="~~~~~~~~~~ RTMDet + RTMPose Target Point Publisher ~~~~~~~~~~\n"
                    "Runs the ONNX RTMDet detector and the ONNX RTMPose model on "
                    "the camera SHM\nand publishes 1 target point for the camera "
                    "where the keypoint is closest to the center.",
        formatter_class=RawTextHelpFormatter
    )
    models = parser.add_argument_group('model arguments')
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
             "the tail is not taken for the head)",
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
        "-z", "--plane-height",
        help="height of the projection plane above the ArUco marker\n"
             f"(default: {DEFAULT_PLANE_HEIGHT:g} [m] = table height + target height\n"
             "- marker height of config.yaml)",
        type=float,
        default=DEFAULT_PLANE_HEIGHT
    )
    optional.add_argument(
        "--debug",
        action="store_true",
        help="debug mode - show e.g.: inference time"
    )
    optional.add_argument(
        "--gui",
        action="store_true",
        help="show a window with the inference of every camera (box, keypoints,\n"
             "selected camera and published point); q or Esc closes it"
    )
    optional.add_argument(
        "--show-xyz",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="write the published x y z (wbase) large next to the keypoint in the\n"
             "GUI (default: on; --no-show-xyz switches it off)"
    )
    optional.add_argument(
        "--gui-rotate",
        type=int,
        nargs="+",
        default=DEFAULT_GUI_ROTATE,
        metavar="DEG",
        help="turn the camera images in the GUI (and --record-gui), one angle per\n"
             "camera in camera order (cam 0 cam 1 ...): 0, 90, -90 or 180 [deg],\n"
             "positive = counter-clockwise; only the display, inference, projection\n"
             "and transformation are not changed (default: "
             f"{' '.join(str(d) for d in DEFAULT_GUI_ROTATE)})"
    )
    optional.add_argument(
        "--record-gui",
        nargs="?",
        const=DEBUG_DIR,
        default=None,
        metavar="DIR",
        help="save the GUI images (also without --gui) as MP4 + CSV with the time\n"
             f"of every frame into DIR (default: {DEBUG_DIR}); for\n"
             "debug/make_video.py --gui2d"
    )
    optional.add_argument(
        "--record-raw",
        nargs="?",
        const=DEBUG_DIR,
        default=None,
        metavar="DIR",
        help="save every frame of every camera as the models get it (clean, JPEG)\n"
             "with the predictions (JSONL + COCO keypoints) into\n"
             f"DIR/raw_2d_cam<idx>_<date>_<time> (default DIR: {DEBUG_DIR})"
    )

    args = parser.parse_args()
    if any(d not in GUI_ROTATIONS for d in args.gui_rotate):
        parser.error("--gui-rotate: every angle must be 0, 90, -90 or 180")
    return args


class TargetPublisher(Node):
    """Thin ROS 2 wrapper that publishes the target point."""

    def __init__(self, topic="target_point_2d", frame_id="wbase"):
        """Create the node ``rtm_target_publisher`` with a TargetPoints
        publisher on `topic`; `frame_id` goes into every header.

        """
        super().__init__("rtm_target_publisher")
        self.pub = self.create_publisher(TargetPoints, topic, 10)
        self.frame_id = frame_id

    def publish_xyz(self, xyz, frame_ts=None, nose=None):
        """Publish the first three values of `xyz` (m) as TargetPoints.
        ``header.stamp`` is `frame_ts` (frame arrival time in s),
        ``inference_stamp`` is the current node clock time.
        `nose` (first three values, m, wbase) goes into the same message
        (nose_valid = True); None: nose_valid = False.

        """
        msg = TargetPoints()
        msg.header.stamp = Time(seconds=frame_ts).to_msg()
        msg.header.frame_id = self.frame_id
        msg.inference_stamp = self.get_clock().now().to_msg()
        msg.neck_valid = True
        msg.neck.x, msg.neck.y, msg.neck.z = (float(v) for v in xyz[:3])
        if nose is not None:
            msg.nose_valid = True
            msg.nose.x, msg.nose.y, msg.nose.z = (float(v) for v in nose[:3])
        self.pub.publish(msg)


def detect_keypoint(detector, pose, bgr, kpt_idx, target):
    """Run RTMDet + RTMPose on one frame.
    Uses the highest scoring box of the detector class index `target`
    (TARGET_CLASS) as crop for RTMPose; boxes of other classes are
    never used.

    return
        (keypoint (x, y, conf), detection row, all keypoints, target
        boxes) or (None, None, None, target boxes) if no target box

    """
    detections = detector.predict(bgr)
    if len(detections):
        detections = detections[detections[:, 5] == target]
    if not len(detections):
        return None, None, None, detections

    best = detections[0]  # decode_rtmdet sorts by score, descending
    kpts = pose.predict(bgr, bbox=best[:4])
    return kpts[kpt_idx], best, kpts, detections


GUI_WINDOW = "ids_2d_target_pub"
GUI_TILE_HEIGHT = 480  # px, every camera image is scaled to this height


GUI_ROTATIONS = {0: None, 90: cv2.ROTATE_90_COUNTERCLOCKWISE, -90: cv2.ROTATE_90_CLOCKWISE,
                 180: cv2.ROTATE_180, -180: cv2.ROTATE_180}


def gui_rotation(args, cam_idx):
    """--gui-rotate angle (deg) of camera `cam_idx`; 0 for cameras
    without a value.

    """
    return args.gui_rotate[cam_idx] if cam_idx < len(args.gui_rotate) else 0


def rotate_pixel(pixel, size, deg):
    """Pixel (x, y) of an image of `size` (w, h) after turning the
    image by `deg` (0, 90, -90, 180; positive = counter-clockwise).

    """
    x, y = pixel
    w, h = size
    if deg == 90:
        return y, w - 1 - x
    if deg == -90:
        return h - 1 - y, x
    if deg in (180, -180):
        return w - 1 - x, h - 1 - y
    return x, y


def draw_camera(bgr, cam_idx, serial, det, kpts, kpt_idx, conf_thr, status, rot=0):
    """Return a copy of `bgr` with the detection box, keypoints and a
    status line drawn on it, turned by `rot` deg for the GUI
    (--gui-rotate; the status line is written after turning).
    det / kpts are None when nothing was detected.  The target keypoint
    is drawn large (filled = above --conf-thr, ring = below), the others
    small.

    """
    img = bgr.copy()
    if det is not None:
        x0, y0, x1, y1 = (int(round(float(v))) for v in det[:4])
        cv2.rectangle(img, (x0, y0), (x1, y1), (0, 255, 0), 2)
        cv2.putText(img, f"{float(det[4]):.2f}", (x0, max(y0 - 8, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2, cv2.LINE_AA)
    if kpts is not None:
        for j, (x, y, c) in enumerate(kpts):
            if not np.isfinite([x, y]).all():
                continue
            p = (int(round(float(x))), int(round(float(y))))
            if j == kpt_idx:
                col = (0, 0, 255) if c >= conf_thr else (0, 165, 255)
                cv2.circle(img, p, 9, col, -1 if c >= conf_thr else 2, cv2.LINE_AA)
            else:
                cv2.circle(img, p, 4, (255, 255, 0), -1, cv2.LINE_AA)
    if GUI_ROTATIONS[rot] is not None:
        img = cv2.rotate(img, GUI_ROTATIONS[rot])
    cv2.putText(img, f"cam {cam_idx} ({serial})  {status}", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, f"cam {cam_idx} ({serial})  {status}", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
    return img


def draw_published(img, pixel, xyz):
    """Write the published point (x, y, z in wbase, m) large next to the
    target keypoint of the selected camera.

    """
    x, y = int(round(pixel[0])), int(round(pixel[1]))
    lines = [f"x {xyz[0]:+.3f} m", f"y {xyz[1]:+.3f} m", f"z {xyz[2]:+.3f} m"]
    h, w = img.shape[:2]
    scale, thick, step = 1.1, 2, 38
    tx = x + 20 if x + 20 + 260 < w else max(x - 280, 5)          # right of the keypoint, else left of it
    ty = min(max(y - step, 40), h - step * len(lines))
    for k, text in enumerate(lines):
        org = (tx, ty + k * step)
        cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 4, cv2.LINE_AA)
        cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 255), thick, cv2.LINE_AA)
    cv2.putText(img, "wbase", (tx, ty + len(lines) * step - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 1, cv2.LINE_AA)


def make_grid(tiles, selected, footer):
    """Put the camera images side by side (same height), frame the
    selected one red, add a footer line.

    """
    row = []
    for i in sorted(tiles):
        t = tiles[i]
        scale = GUI_TILE_HEIGHT / t.shape[0]
        t = cv2.resize(t, (int(round(t.shape[1] * scale)), GUI_TILE_HEIGHT))
        if i == selected:
            cv2.rectangle(t, (0, 0), (t.shape[1] - 1, t.shape[0] - 1), (0, 0, 255), 6)
        row.append(t)
    grid = np.hstack(row)
    bar = np.zeros((40, grid.shape[1], 3), dtype=grid.dtype)
    cv2.putText(bar, footer, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
    return np.vstack([grid, bar])


def make_group_callback(
    args,
    detector,
    pose,
    ros_node,
    intrinsics,
    serials,
    markers,
    wbases,
    view=None,
    raws=None
):
    """Create a subscriber callback that runs the models per frame
    group.

    args
        script arguments
    detector
        OnnxRTMDet instance
    pose
        OnnxRTMPose instance
    ros_node
        instance of rclpy Node
    intrinsics
        {cam_idx: (cam_mtx, dist)}
    serials
        {cam_idx: serial number}
    markers
        base for every camera serial
    wbases
        robo world base transformations for every camera serial
    view
        with --gui: dict {"lock", "image"}; the callback puts the newest
        overlay image there, the main thread shows it
    raws
        with --record-raw: {cam_idx: RawRecorder}; every frame goes
        there with its prediction

    return
        callback function taking (group)

    """

    def on_group(group: SyncedGroup):
        """Detect the keypoint in every frame of `group`, pick the most
        centred camera and publish its point in wbase.

        """
        indices = sorted(group.frames)

        t0 = time.perf_counter()
        center_scores, keypoints, timestamps, noses = {}, {}, {}, {}
        tiles, sizes = {}, {}
        result = {"selected": None, "text": ""}
        raw = {}                                   # --record-raw: cam_idx -> (bgr, record, why)

        for i in indices:
            frame = group.frames[i]
            bgr = shmu.to_bgr(frame.image, frame.metadata)

            kpt, det, kpts, dets = detect_keypoint(detector, pose, bgr, args.keypoint, args.target)
            if raws is not None and i in raws:
                why = "no detection"
                if kpt is not None:
                    c = float(kpt[2])
                    if not np.isfinite([float(v) for v in kpt]).all() or c < args.conf_thr:
                        why = f"keypoint conf {c:.2f} < {args.conf_thr}"
                    else:
                        why = None                 # a candidate: decided by publish_target()
                raw[i] = (bgr, {
                    "arrival_time": float(frame.arrival_time), "wall_time": time.time(),
                    "detections": [[float(c) for c in d[:5]] for d in dets],
                    "keypoints": None if kpts is None else [[float(c) for c in k] for k in kpts]}, why)
            if kpt is None:
                if args.debug:
                    print(f"cam {i}: no detection")
                if view is not None:
                    tiles[i] = draw_camera(bgr, i, serials.get(i), None, None,
                                           args.keypoint, args.conf_thr, "no detection",
                                           gui_rotation(args, i))
                continue

            x, y, conf = (float(v) for v in kpt)
            if args.debug:
                print(f"cam {i}: det {det[4]:.3f}  kpt ({x:.1f}, {y:.1f}) conf {conf:.3f}")
            if view is not None:
                tiles[i] = draw_camera(bgr, i, serials.get(i), det, kpts, args.keypoint,
                                       args.conf_thr, f"det {float(det[4]):.2f}  kpt conf {conf:.2f}",
                                       gui_rotation(args, i))
                sizes[i] = (bgr.shape[1], bgr.shape[0])

            if not np.isfinite([x, y, conf]).all() or conf < args.conf_thr:
                continue

            h, w = bgr.shape[:2]
            center_scores[i] = center_score((x, y), (w, h))
            keypoints[i] = (x, y)
            timestamps[i] = frame.arrival_time
            if args.nose_idx is not None:
                xn, yn, cn = (float(v) for v in kpts[args.nose_idx])
                if np.isfinite([xn, yn, cn]).all() and cn >= args.conf_thr:
                    noses[i] = (xn, yn)

        t1 = time.perf_counter()
        if args.debug:
            print(f"Inference {(t1 - t0) * 1000.0:5.1f} ms ({len(indices)} cams)")

        try:
            publish_target(center_scores, keypoints, timestamps, noses, result)
        finally:
            sel, done = result["selected"], result.get("xyz") is not None
            for i, (bgr, record, why) in raw.items():
                if why is None:
                    why = ("" if i == sel and done else
                           f"cam {sel} more centred" if sel is not None and i != sel else
                           "not published (ray does not hit the plane)")
                raws[i].write(bgr, dict(record, published=not why, why=why,
                                        wbase_xyz=result["xyz"] if not why else None))
            if view is not None and tiles:
                if args.show_xyz and result.get("xyz") is not None and result["selected"] in tiles:
                    sel = result["selected"]
                    draw_published(tiles[sel], rotate_pixel(result["pixel"], sizes[sel], gui_rotation(args, sel)),
                                   result["xyz"])
                footer = f"{(t1 - t0) * 1000.0:5.1f} ms  " + (result["text"] or "no target published")
                grid = make_grid(tiles, result["selected"], footer)
                with view["lock"]:
                    view["image"] = grid
                if view.get("rec") is not None:
                    view["rec"].write(grid)

    def publish_target(center_scores, keypoints, timestamps, noses, result):
        """Select the most centred camera, project its keypoint to wbase
        and publish it (fills `result` for the GUI).
        The nose of that camera (`noses`, if detected) is projected onto
        the same plane and published first.

        """
        if not center_scores:
            print("[WARNING] no keypoint above threshold in any camera")
            return

        target_idx = max(center_scores, key=center_scores.get)
        result["selected"] = target_idx

        try:
            serial = serials[target_idx]
            marker = markers[serial]
            cam_mtx, dist = intrinsics[target_idx]

            xyz = pixel_to_plane(
                keypoints[target_idx],
                marker["transform"],
                cam_mtx,
                dist,
                plane_height=args.plane_height
            )
            if xyz is None:
                print(f"[WARNING] cam {target_idx}: ray does not hit the plane")
                return

            xyz_homo = np.append(xyz, 1.0)
            T_wbase = np.array(wbases[serial], dtype=np.float64)
            xyz_T = T_wbase @ xyz_homo

            nose_T = None                              # the nose of the same camera, in the same message
            if target_idx in noses:
                nose = pixel_to_plane(noses[target_idx], marker["transform"], cam_mtx, dist,
                                      plane_height=args.plane_height)
                if nose is not None:
                    nose_T = T_wbase @ np.append(nose, 1.0)
            ros_node.publish_xyz(xyz_T, timestamps[target_idx], nose_T)
            xyz_info = ", ".join([f"{float(e):.3f}" for e in xyz_T[:3]])
            print(f"published /target_point_2d (cam {target_idx}) {xyz_info}")
            result["text"] = f"published cam {target_idx}: wbase {xyz_info} m"
            result["xyz"] = [float(e) for e in xyz_T[:3]]
            result["pixel"] = keypoints[target_idx]

        except (KeyError, IndexError) as e:
            print(f"[WARNING] could not calculate target point - error: {e}")

    return on_group


def main(args):
    """Load the models and calibrations, start the SHM multi-camera
    subscriber and run until Ctrl+C.

    args
        parsed options from argparser(); ``args.keypoint`` is replaced
        by the resolved keypoint index.

    """
    detector = OnnxRTMDet(
        args.det_model,
        device=args.device,
        score_threshold=args.det_thr,
        iou_threshold=args.det_iou,
        config_path=args.det_config,
    )
    pose = OnnxRTMPose(
        args.pose_model,
        device=args.device,
        config_path=args.pose_config,
    )
    if TARGET_CLASS not in detector.classes:
        sys.exit(f"detector {args.det_model} has no class '{TARGET_CLASS}' (detection.target_class): {detector.classes}")
    args.target = detector.classes.index(TARGET_CLASS)   # only these boxes are followed
    args.keypoint, kpt_name = resolve_keypoint(pose, args.keypoint)
    try:
        args.nose_idx = resolve_keypoint(pose, NOSE_KEYPOINT)[0]
    except ValueError:
        args.nose_idx = None                           # model without a nose: nose_valid always False
    print(f"RTMDet input size  : {detector.input_size} classes: {detector.classes} (followed: {TARGET_CLASS})")
    print(f"RTMPose input size : {pose.input_size}")
    print(f"target keypoint    : {args.keypoint} ({kpt_name})")

    # the topic only after the models are loaded (as the 3D publisher): follow.sh starts the follower once both
    # topics have their publisher
    rclpy.init()
    ros_node = TargetPublisher(topic="target_point_2d", frame_id="wbase")

    cams = load_device_register_csv(CAMERA_REGISTER, only_rgb=True)
    indices = [c.idx for c in cams]
    serials = {c.idx: c.serial for c in cams}

    intrinsics = {c.idx: load_intrinsics(INTRINSICS_PATH, c.serial) for c in cams}
    markers = load_yaml(ARUCO_BASE_PATH)
    wbase_transformations = load_yaml(ROBO_BASE_TRANSFORMATION_PATH)
    for c in cams:
        check_calibration(c.serial, intrinsics[c.idx][0], markers, wbase_transformations)

    view = None
    if args.gui or args.record_gui:
        view = {"lock": threading.Lock(), "image": None,
                "rec": GuiRecorder(args.record_gui, "2d") if args.record_gui else None}
    if args.gui:
        cv2.namedWindow(GUI_WINDOW, cv2.WINDOW_NORMAL)  # resizable

    raws = None
    if args.record_raw:
        names = pose.settings.get("keypoint_names") or {}
        if isinstance(names, list):
            names = {str(i): nm for i, nm in enumerate(names)}
        n_kpts = len(names) or int(pose.settings.get("num_keypoints", 0))
        names = [names.get(str(i), f"kp{i}") for i in range(n_kpts)]
        raws = {i: RawRecorder(args.record_raw, TARGET_CLASS, names, pose.settings.get("skeleton", []),
                               args.conf_thr, name=f"2d_cam{i}", source="ids_2d_target_pub.py")
                for i in indices}

    gcb = make_group_callback(
        args,
        detector,
        pose,
        ros_node,
        intrinsics,
        serials,
        markers,
        wbase_transformations,
        view,
        raws
    )

    multi = MultiSubscriber(device_indices=indices, group_callback=gcb)

    try:
        multi.start()
        print("Inference running. Press Ctrl+C to stop.")

        while multi.is_spinning:
            if not args.gui:
                time.sleep(0.05)
                continue
            # the window is drawn in the main thread; the callback only hands over the newest image
            with view["lock"]:
                img, view["image"] = view["image"], None
            if img is not None:
                cv2.imshow(GUI_WINDOW, img)
            if (cv2.waitKey(30) & 0xFF) in (ord("q"), 27):
                break

    except KeyboardInterrupt:
        print("\nStopping...")

    finally:
        multi.stop()
        if view is not None and view["rec"] is not None:
            view["rec"].close()
        for r in (raws or {}).values():
            r.close()
        if args.gui:
            cv2.destroyAllWindows()

        ros_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    args = argparser()
    main(args)
