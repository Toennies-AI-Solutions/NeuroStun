"""RTMPose raw-SimCC ONNX inference, without PyTorch or MMPose
dependencies.

Expects the raw SimCC outputs 'simcc_x' [1, K, Wx] and 'simcc_y'
[1, K, Wy] (not graphs with decoded coordinates).
Uses the current config's non-UDP affine crop and use_dark=False
decoder.
"""

import json
from pathlib import Path

import cv2
import numpy as np

from .onnx_base_runner import OnnxBaseRunner


def preprocess_rtmpose(frame, input_size, bbox=None, padding=1.25,
                       mean=(123.675, 116.28, 103.53),
                       std=(58.395, 57.12, 57.375), color="RGB"):
    """BGR image + optional XYXY box -> normalized NCHW blob and crop
    affine.
    Box expansion (1.25), aspect correction and affine sampling match
    GetBBoxCenterScale + TopdownAffine(use_udp=False), with zero
    rotation.
    input_size is (width, height). Padding outside the image is black.

    """
    if frame is None or frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError('Expected a BGR image of shape (H, W, 3)')
    w, h = input_size
    box = np.asarray(bbox if bbox is not None else
                     [0, 0, frame.shape[1], frame.shape[0]], dtype=np.float32)
    if box.shape != (4,) or not np.isfinite(box).all() or (box[2:] <= box[:2]).any():
        raise ValueError('bbox must be finite XYXY coordinates with positive width/height')
    if not np.isfinite(padding) or padding <= 0:
        raise ValueError('padding must be positive')
    center = (box[:2] + box[2:]) * 0.5
    scale = (box[2:] - box[:2]) * padding
    aspect = w / h
    if scale[0] > scale[1] * aspect:
        scale[1] = scale[0] / aspect
    else:
        scale[0] = scale[1] * aspect
    # Three points reproduce MMPose get_warp_matrix for rotation=0.
    src = np.array([center, center + [0, -scale[0] / 2],
                    center + [-scale[0] / 2, -scale[0] / 2]], np.float32)
    dst = np.array([[w / 2, h / 2], [w / 2, h / 2 - w / 2],
                    [0, h / 2 - w / 2]], np.float32)
    affine = cv2.getAffineTransform(src, dst)
    image = cv2.warpAffine(frame, affine, (w, h), flags=cv2.INTER_LINEAR,
                           borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    if color == 'RGB':
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    elif color != 'BGR':
        raise ValueError('color must be RGB or BGR')
    image = (image.astype(np.float32) - np.asarray(mean, np.float32)) / np.asarray(std, np.float32)
    return np.ascontiguousarray(image.transpose(2, 0, 1)[None]), affine


def decode_simcc(simcc_x, simcc_y, affine, simcc_split_ratio=2.0):
    """MMDeploy raw-SimCC decoding, returning (K, 3): original x, y,
    score.
    Score = min(max(x logits), max(y logits)), without softmax or
    clipping.
    Nonpositive scores set crop-space bin positions to -1 before
    rescaling, as in MMDeploy SimCCLabelDecode. One crop per call is
    supported.

    """
    x, y = np.asarray(simcc_x), np.asarray(simcc_y)
    if x.ndim != 3 or y.ndim != 3 or x.shape[:2] != y.shape[:2] or x.shape[0] != 1:
        raise ValueError('Expected SimCC outputs [1, K, Wx] and [1, K, Wy]')
    if not np.isfinite(simcc_split_ratio) or simcc_split_ratio <= 0:
        raise ValueError('simcc_split_ratio must be positive')
    scores = np.minimum(x.max(axis=-1), y.max(axis=-1))[0]
    points = np.stack([x.argmax(axis=-1)[0], y.argmax(axis=-1)[0]], axis=-1).astype(np.float32)
    points[scores <= 0] = -1
    points /= simcc_split_ratio
    inverse = cv2.invertAffineTransform(affine)
    points = points @ inverse[:, :2].T + inverse[:, 2]
    return np.column_stack([points, scores]).astype(np.float32)


class OnnxRTMPose(OnnxBaseRunner):
    """Load a raw-SimCC model and predict keypoints in original image
    pixels.

    predict(frame, bbox=None) -> float32 (K, 3), rows (x, y,
    confidence).
    bbox is XYXY in original pixels; None uses the full image as the
    box.
    No object detector is included. For neck-centered training crops,
    supply comparable boxes during inference. Confidence is not a
    probability.
    """

    def __init__(self, model_path, device="auto", input_size=None,
                 simcc_split_ratio=None, padding=None, config_path=None):
        super().__init__(str(model_path), device)
        sidecar = Path(config_path) if config_path else Path(model_path).with_suffix('.json')
        if config_path and not sidecar.is_file():
            raise FileNotFoundError(f'Config JSON not found: {sidecar}')
        self.settings = json.loads(sidecar.read_text()) if sidecar.exists() else {}
        self.settings.update({key: json.loads(value) if value.startswith(('[', '{')) else value
                              for key, value in self.metadata.items()})
        if input_size is None:
            input_size = self.settings.get('input_size_wh')
        if input_size is None:
            input_size = (self.input_shape[3], self.input_shape[2])
        if len(input_size) != 2 or any(not isinstance(v, int) or v <= 0 for v in input_size):
            raise ValueError('Provide input_size=(width, height) for a dynamic spatial input')
        self.input_size = tuple(input_size)
        if len(self.input_shape) != 4:
            raise ValueError('Expected NCHW model input')
        for actual, requested in zip(self.input_shape[2:], reversed(self.input_size)):
            if isinstance(actual, int) and actual != requested:
                raise ValueError('input_size differs from the static ONNX input shape')
        self.simcc_split_ratio = float(simcc_split_ratio if simcc_split_ratio is not None
                                      else self.settings.get('simcc_split_ratio', 2.0))
        self.padding = float(padding if padding is not None
                             else self.settings.get('bbox_padding', 1.25))
        if not {'simcc_x', 'simcc_y'}.issubset(self.output_names):
            raise ValueError(f"Expected raw outputs 'simcc_x' and 'simcc_y', got {self.output_names}")

    def preprocess(self, frame, bbox=None):
        return preprocess_rtmpose(
            frame, self.input_size, bbox, self.padding,
            self.settings.get('mean', (123.675, 116.28, 103.53)),
            self.settings.get('std', (58.395, 57.12, 57.375)),
            self.settings.get('input_color', 'RGB'))

    def predict_raw(self, frame, bbox=None):
        """Return ((simcc_x, simcc_y), affine).

        """
        blob, affine = self.preprocess(frame, bbox)
        outputs = dict(zip(self.output_names, self.run(blob)))
        x, y = outputs['simcc_x'], outputs['simcc_y']
        expected = [round(size * self.simcc_split_ratio) for size in self.input_size]
        if x.shape[-1] != expected[0] or y.shape[-1] != expected[1]:
            raise ValueError('SimCC dimensions do not match input_size and split ratio')
        return (x, y), affine

    def postprocess(self, outputs, affine):
        return decode_simcc(*outputs, affine, self.simcc_split_ratio)

    def predict(self, frame, bbox=None):
        outputs, affine = self.predict_raw(frame, bbox)
        return self.postprocess(outputs, affine)
