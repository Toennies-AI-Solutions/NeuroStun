"""RTMDet ONNX runner (raw outputs, no NMS in the graph); requires no
PyTorch.

predict(BGR frame) returns float32 (N, 6): x1, y1, x2, y2, score,
class_id.
Coordinates are original-image pixels; class IDs are zero-based model
IDs.
"""

import json
from pathlib import Path

import cv2
import numpy as np

from .onnx_base_runner import OnnxBaseRunner


def preprocess_rtmdet(frame, input_size, mean=(103.53, 116.28, 123.675),
                      std=(57.375, 57.12, 58.395), color='BGR'):
    """Aspect-preserving resize, right/bottom pad=114, normalization,
    NCHW.
    input_size is (width, height). Returned geometry tracks actual
    rounded resize factors, not just the nominal aspect-preserving
    scale.

    """
    if frame is None or frame.ndim != 3 or frame.shape[2] != 3 or not frame.size:
        raise ValueError('Expected a nonempty BGR image (H, W, 3)')
    width, height = input_size
    original_h, original_w = frame.shape[:2]
    ratio = min(width / original_w, height / original_h)
    resized_w = max(1, min(width, int(original_w * ratio + 0.5)))
    resized_h = max(1, min(height, int(original_h * ratio + 0.5)))
    image = cv2.resize(frame, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR)
    image = cv2.copyMakeBorder(image, 0, height - resized_h, 0, width - resized_w,
                               cv2.BORDER_CONSTANT, value=(114, 114, 114))
    if color == 'RGB':
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    elif color != 'BGR':
        raise ValueError('input_color must be RGB or BGR')
    image = (image.astype(np.float32) - np.asarray(mean, np.float32)) / np.asarray(std, np.float32)
    geometry = dict(original_size=(original_w, original_h), resized_size=(resized_w, resized_h),
                    scale_xy=(resized_w / original_w, resized_h / original_h))
    return np.ascontiguousarray(image.transpose(2, 0, 1)[None]), geometry


def nms_xyxy(boxes, scores, iou_threshold):
    """Greedy NMS using continuous XYXY coordinates (no +1 pixel
    offset).

    """
    order = np.argsort(-scores, kind='stable')
    kept = []
    areas = np.prod(np.maximum(boxes[:, 2:] - boxes[:, :2], 0), axis=1)
    while order.size:
        current = order[0]
        kept.append(current)
        rest = order[1:]
        low = np.maximum(boxes[current, :2], boxes[rest, :2])
        high = np.minimum(boxes[current, 2:], boxes[rest, 2:])
        intersection = np.prod(np.maximum(high - low, 0), axis=1)
        union = areas[current] + areas[rest] - intersection
        iou = np.divide(intersection, union, out=np.zeros_like(intersection), where=union > 0)
        order = rest[iou <= iou_threshold]
    return np.asarray(kept, dtype=np.int64)


def decode_rtmdet(boxes, scores, geometry, score_threshold=0.3,
                   iou_threshold=0.65, max_detections=100, nms_pre=30000):
    """Threshold sigmoid scores, clip, class-wise NMS and rescale to
    original.
    Inputs are the exporter's [1, N, 4] boxes and [1, N, C]
    probabilities. Each above-threshold class is considered, including
    multiple classes per candidate. Empty results have shape (0, 6).

    """
    boxes, scores = np.asarray(boxes), np.asarray(scores)
    if (boxes.ndim != 3 or scores.ndim != 3 or boxes.shape[0] != 1
            or boxes.shape[2] != 4 or boxes.shape[:2] != scores.shape[:2]):
        raise ValueError('Expected boxes [1, N, 4] and scores [1, N, C]')
    if not (0 <= score_threshold <= 1 and 0 <= iou_threshold <= 1):
        raise ValueError('Score and IoU thresholds must be in [0, 1]')
    if max_detections <= 0 or nms_pre <= 0:
        raise ValueError('max_detections and nms_pre must be positive')
    boxes = boxes[0].astype(np.float32, copy=True)
    scores = scores[0]
    finite = np.isfinite(boxes).all(axis=1)
    w, h = geometry['resized_size']
    boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, w)
    boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, h)
    valid = finite & (boxes[:, 2] > boxes[:, 0]) & (boxes[:, 3] > boxes[:, 1])
    candidates, labels = np.nonzero((scores > score_threshold) & np.isfinite(scores) & valid[:, None])
    if not candidates.size:
        return np.empty((0, 6), dtype=np.float32)
    confidence = scores[candidates, labels]
    top = np.argsort(-confidence, kind='stable')[:nms_pre]
    candidates, labels, confidence = candidates[top], labels[top], confidence[top]
    selected_boxes = boxes[candidates]
    kept = []
    for label in np.unique(labels):
        subset = np.flatnonzero(labels == label)
        kept.extend(subset[nms_xyxy(selected_boxes[subset], confidence[subset], iou_threshold)])
    kept = np.asarray(kept, dtype=np.int64)
    kept = kept[np.argsort(-confidence[kept], kind='stable')[:max_detections]]
    result_boxes = selected_boxes[kept].copy()
    sx, sy = geometry['scale_xy']
    result_boxes /= np.array([sx, sy, sx, sy], np.float32)
    return np.column_stack([result_boxes, confidence[kept], labels[kept]]).astype(np.float32)


class OnnxRTMDet(OnnxBaseRunner):
    """Detector runner; reads the exporter's JSON next to the ONNX
    model.

    Defaults (mean, std, thresholds) are those of the MMDetection
    RTMDet configs. Expects decoded 'boxes' [1, N, 4] (x1, y1, x2, y2
    in input pixels) and sigmoid 'scores' [1, N, C] outputs, without
    NMS inside the graph.
    MMDeploy graphs with built-in NMS have a different output contract.
    """

    def __init__(self, model_path, device='auto', input_size=None,
                 score_threshold=None, iou_threshold=None, max_detections=100,
                 config_path=None):
        super().__init__(str(model_path), device)
        sidecar = Path(config_path) if config_path else Path(model_path).with_suffix('.json')
        if config_path and not sidecar.is_file():
            raise FileNotFoundError(f'Config JSON not found: {sidecar}')
        self.settings = json.loads(sidecar.read_text()) if sidecar.exists() else {}
        for key, value in self.metadata.items():
            try:
                self.settings[key] = json.loads(value)
            except ValueError:
                self.settings[key] = value
        if len(self.input_shape) != 4:
            raise ValueError('Expected NCHW input')
        size = input_size or self.settings.get('input_size_wh') or (self.input_shape[3], self.input_shape[2])
        if len(size) != 2 or any(not isinstance(v, int) or v <= 0 for v in size):
            raise ValueError('Provide input_size=(width, height) for dynamic spatial input')
        self.input_size = tuple(size)
        for actual, requested in zip(self.input_shape[2:], reversed(size)):
            if isinstance(actual, int) and actual != requested:
                raise ValueError('input_size differs from static model dimensions')
        if self.input_shape[0] not in (1, None) and isinstance(self.input_shape[0], int):
            raise ValueError('Runner requires a model accepting batch size 1')
        if not {'boxes', 'scores'}.issubset(self.output_names):
            raise ValueError("Expected outputs 'boxes' [1, N, 4] and 'scores' [1, N, C] (no NMS in the graph), "
                             f'got {self.output_names}')
        if self.settings.get('nms_in_graph', False):
            raise ValueError('Models with NMS in the graph are not supported')
        self.classes = self.settings.get('classes', ['object'])
        self.score_threshold = float(score_threshold if score_threshold is not None else
                                     self.settings.get('recommended_score_threshold', 0.3))
        self.iou_threshold = float(iou_threshold if iou_threshold is not None else
                                   self.settings.get('nms_iou_threshold', 0.65))
        self.max_detections = int(max_detections)
        if not (0 <= self.score_threshold <= 1 and 0 <= self.iou_threshold <= 1):
            raise ValueError('Score and IoU thresholds must be in [0, 1]')
        if self.max_detections <= 0:
            raise ValueError('max_detections must be positive')

    def preprocess(self, frame):
        return preprocess_rtmdet(frame, self.input_size,
                                  self.settings.get('mean', (103.53, 116.28, 123.675)),
                                  self.settings.get('std', (57.375, 57.12, 58.395)),
                                  self.settings.get('input_color', 'BGR'))

    def predict_raw(self, frame):
        """Return ((boxes, scores), geometry) before thresholding and
        NMS.

        """
        blob, geometry = self.preprocess(frame)
        values = dict(zip(self.output_names, self.run(blob)))
        return (values['boxes'], values['scores']), geometry

    def postprocess(self, outputs, geometry):
        return decode_rtmdet(*outputs, geometry, self.score_threshold,
                             self.iou_threshold, self.max_detections)

    def predict(self, frame):
        outputs, geometry = self.predict_raw(frame)
        return self.postprocess(outputs, geometry)
