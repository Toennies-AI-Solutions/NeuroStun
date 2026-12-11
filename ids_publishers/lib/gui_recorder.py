"""Record the GUI images of a publisher (--record-gui) as MP4 plus a CSV
with the wall-clock time of every frame.

The CSV times (``time.time()``, s since 1970) are on the same clock as
the receive times in a rosbag, so
``debug/make_video.py --gui2d / --gui3d`` can put the GUI next to the
replay of the recording, frame-accurate.

    # -> <directory>/gui_2d_<date>_<time>.mp4 / .csv
    rec = GuiRecorder(directory, "2d")
    # any size; all frames are scaled to the size of the first one
    rec.write(bgr_image)
    rec.close()
"""

import csv
import os
import time

import cv2

FPS = 10   # nominal playback rate of the MP4 only; the true frame times are in the CSV


class GuiRecorder:
    """MP4 + CSV writer for GUI frames of irregular rate."""

    def __init__(self, directory, name):
        """Prepare ``<directory>/gui_<name>_<date>_<time>.mp4`` and
        ``.csv`` (the video opens with the first frame).

        """
        directory = os.path.expanduser(directory)
        os.makedirs(directory, exist_ok=True)
        base = os.path.join(directory, time.strftime(f"gui_{name}_%Y%m%d_%H%M%S"))
        self.video_path = base + ".mp4"
        self.csv_file = open(base + ".csv", "w", newline="")
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(["frame", "wall_time_s"])
        self.writer = None
        self.size = None
        self.n = 0
        print(f"recording the GUI into {self.video_path}")

    def write(self, img):
        """Append one BGR frame with the current wall-clock time."""
        t = time.time()
        if self.writer is None:
            h, w = img.shape[:2]
            self.size = (w - w % 2, h - h % 2)                     # even size for the codec
            self.writer = cv2.VideoWriter(self.video_path, cv2.VideoWriter_fourcc(*"mp4v"), FPS, self.size)
        if (img.shape[1], img.shape[0]) != self.size:
            img = cv2.resize(img, self.size)
        self.writer.write(img)
        self.csv.writerow([self.n, f"{t:.6f}"])
        self.n += 1

    def close(self):
        """Finish the MP4 and the CSV."""
        if self.writer is not None:
            self.writer.release()
        self.csv_file.close()
        print(f"GUI recording: {self.n} frames in {self.video_path}")
