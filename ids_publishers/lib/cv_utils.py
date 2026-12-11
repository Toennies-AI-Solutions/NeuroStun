import math

import cv2
import numpy as np


def pixel_to_plane(pixel, transform, cam_mtx, dist, plane_height=0.0):
    """Project a pixel onto a horizontal plane in the ArUco frame.
    Casts a ray from the camera center through the pixel and
    intersects it with the plane z = plane_height, expressed in the
    ArUco marker coordinate system (z = 0 is the marker surface).

    pixel
        (x, y) pixel coordinates in the original image
    transform
        4x4 T_cam_marker matrix (marker pose in the camera frame)
    cam_mtx
        camera matrix of shape (3, 3)
    dist
        distortion coefficients
    plane_height
        z value of the plane in the ArUco frame, same unit as the
        translation of the transform (e.g. meters)

    return
        numpy array [x, y, z] of the intersection in the ArUco
        frame, or None if the ray is parallel to the plane or the
        plane lies behind the camera

    """
    transform = np.asarray(transform, dtype=np.float64)
    cam_mtx = np.asarray(cam_mtx, dtype=np.float64)
    dist = np.asarray(dist, dtype=np.float64)

    # pixel -> normalized image coordinates (distortion removed)
    pt = np.array([[[pixel[0], pixel[1]]]], dtype=np.float64)
    norm = cv2.undistortPoints(pt, cam_mtx, dist).reshape(2)

    # ray direction in the camera frame (camera center is origin)
    ray_cam = np.array([norm[0], norm[1], 1.0])

    # camera -> marker frame (invert T_cam_marker)
    rot = transform[:3, :3]
    tvec = transform[:3, 3]
    origin = -rot.T @ tvec
    direction = rot.T @ ray_cam

    # intersect with the plane z = plane_height
    if abs(direction[2]) < 1e-9:
        return None

    s = (plane_height - origin[2]) / direction[2]
    if s <= 0:
        return None

    return origin + s * direction


def center_score(keypoint, frame_size):
    """Score how close a keypoint is to the center of a frame.
    The score is 1.0 when the keypoint is exactly in the center and
    falls off linearly with the euclidean distance. A keypoint in a
    corner (or beyond) gets a score of 0.0.

    keypoint
        tuple (x, y) in pixel coordinates
    frame_size
        tuple (w, h) with the frame width and height in pixels

    return
        float score between 0.0 and 1.0

    """
    x, y = keypoint
    w, h = frame_size

    cx = w / 2.0
    cy = h / 2.0

    # distance from the center to a corner is the maximum distance
    max_dist = math.hypot(cx, cy)
    if max_dist == 0:
        return 0.0

    dist = math.hypot(x - cx, y - cy)
    score = 1.0 - dist / max_dist

    return max(0.0, min(1.0, score))
