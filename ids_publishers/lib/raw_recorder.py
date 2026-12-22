"""Record the clean frames of a camera (exactly the image the models
get) together with the model predictions (``--record-raw`` of
``ids_3d_target_pub.py`` and ``ids_2d_target_pub.py``).

    <directory>/raw_<name>_<date>_<time>/     name: 3d, 2d_cam0, ...
        images/000000.jpg, ...   model input: BGR with the colour map
                                 the models were trained on, JPEG
                                 quality JPEG_QUALITY, no drawing
        predictions.jsonl        one line per saved frame: file, times,
                                 all detections, the keypoints
                                 of the best one (u, v, score), what was
                                 published (or why not)
        predictions_coco.json    the same as COCO keypoints, written at
                                 the end: pre-annotations to correct

The images are written in a thread of its own, so the publisher is
not slowed down; if the disk falls behind, frames are dropped (the
number is printed at the end).
"""

import json
import os
import queue
import threading
import time

import cv2

JPEG_QUALITY = 95        # high enough for training, ~5x smaller than PNG
QUEUE_SIZE = 60          # frames waiting for the disk (2 s at 30 fps)


class RawRecorder:
    """Writer for clean frames + predictions (see the module doc)."""

    def __init__(self, directory, category, keypoint_names, skeleton,
                 conf_thr, name="3d", source="ids_3d_target_pub.py"):
        """Create ``<directory>/raw_<name>_<date>_<time>/`` and start
        the writer thread.

        directory
            parent folder of the recording
        category
            class name of the detector (COCO category)
        keypoint_names
            keypoint names of the pose model, in its order
        skeleton
            pairs of keypoint indices (0-based) of the pose model
        conf_thr
            keypoint score from which a keypoint counts as visible in
            the COCO file (v = 2); below: v = 0
        name
            part of the folder name: "3d", "2d_cam0", ...
        source
            script name for the description in the COCO file

        """
        directory = os.path.expanduser(directory)
        self.root = os.path.join(
            directory, time.strftime(f"raw_{name}_%Y%m%d_%H%M%S"))
        self.source = source
        os.makedirs(os.path.join(self.root, "images"), exist_ok=True)
        self.category = category
        self.names = list(keypoint_names)
        self.skeleton = [list(p) for p in skeleton]
        self.conf_thr = conf_thr
        self.jsonl = open(os.path.join(self.root, "predictions.jsonl"),
                          "w")
        self.records = []        # for the COCO file at the end
        self.size = None
        self.n = 0               # frames handed in
        self.dropped = 0
        self.queue = queue.Queue(maxsize=QUEUE_SIZE)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        print(f"recording clean frames + predictions into {self.root}")

    def write(self, bgr, record):
        """Queue one frame and its prediction record.

        bgr
            model input image (uint8 BGR); it is copied
        record
            dict with the prediction (see the publisher); the
            file name and frame number are added here

        """
        name = f"{self.n:06d}.jpg"
        self.n += 1
        record = dict(record, frame=self.n - 1, file=f"images/{name}")
        try:
            self.queue.put_nowait((bgr.copy(), record))
        except queue.Full:
            self.dropped += 1

    def _run(self):
        """Writer thread: image to JPEG, record to the JSONL file."""
        while True:
            item = self.queue.get()
            if item is None:
                return
            img, record = item
            if self.size is None:
                self.size = (img.shape[1], img.shape[0])
            cv2.imwrite(os.path.join(self.root, record["file"]), img,
                        [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            self.jsonl.write(json.dumps(record) + "\n")
            self.records.append(record)

    def close(self):
        """Write the queued frames, the COCO file, and print a summary."""
        self.queue.put(None)
        self.thread.join()
        self.jsonl.close()
        with open(os.path.join(self.root, "predictions_coco.json"),
                  "w") as f:
            json.dump(self.coco(), f)
        print(f"clean recording: {len(self.records)} frames in "
              f"{self.root}" + (f" ({self.dropped} dropped: disk too slow)"
                                if self.dropped else ""))

    def coco(self):
        """The predictions as a COCO keypoints dict: every saved frame
        an image, every frame with a detection one annotation (the best
        box, its keypoints; score >= conf_thr: v = 2, else 0, 0, 0).

        """
        w, h = self.size or (0, 0)
        images, anns = [], []
        for r in self.records:
            images.append({"id": r["frame"], "file_name": r["file"],
                           "width": w, "height": h})
            if not r["detections"] or r["keypoints"] is None:
                continue
            x0, y0, x1, y1, score = r["detections"][0]
            kp = []
            for u, v, s in r["keypoints"]:
                kp += ([round(u, 2), round(v, 2), 2] if s >= self.conf_thr
                       else [0, 0, 0])
            anns.append({"id": len(anns) + 1, "image_id": r["frame"],
                         "category_id": 1,
                         "bbox": [round(x0, 2), round(y0, 2),
                                  round(x1 - x0, 2), round(y1 - y0, 2)],
                         "area": round((x1 - x0) * (y1 - y0), 2),
                         "iscrowd": 0, "score": round(score, 4),
                         "keypoints": kp, "num_keypoints": kp[2::3].count(2)})
        category = {"id": 1, "name": self.category,
                    "supercategory": self.category,
                    "keypoints": self.names,
                    "skeleton": [[a + 1, b + 1] for a, b in self.skeleton]}
        return {"info": {"description": f"{self.source} --record-raw "
                                        "predictions (to be corrected)"},
                "images": images, "annotations": anns,
                "categories": [category]}
