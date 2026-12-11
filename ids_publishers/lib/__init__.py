"""Inference and geometry helpers shared by ids_2d_target_pub.py and
ids_3d_target_pub.py.

    onnx_base_runner.py
        ONNX Runtime session (device / provider selection)
    onnx_rtmdet_model.py
        OnnxRTMDet: RTMDet detector
    onnx_rtmpose_model.py
        OnnxRTMPose: RTMPose keypoints
    cv_utils.py
        pixel_to_plane, center_score
    shm_utils.py
        to_bgr (IDS SHM frame -> BGR image)

Python packages needed: numpy, opencv-python, onnxruntime(-gpu);
shm_utils also needs ids-shm.
"""
