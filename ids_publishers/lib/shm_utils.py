import cv2

from ids_shm.api.color_mapping import get_image_conversion_code


def to_bgr(img, meta):
    """Convert a SHM frame to a 3 channel BGR image.

    img
        numpy array as delivered by the subscriber
    meta
        frame metadata containing the pixel format

    return
        BGR image, or the input if it is already 3 channel

    """
    fmt = meta.parts[0].pixel_format.decode('ascii', errors='ignore')
    cvt_code = get_image_conversion_code(fmt)
    color_code = getattr(cv2, f"COLOR_{cvt_code}")
    return cv2.cvtColor(img, color_code)
