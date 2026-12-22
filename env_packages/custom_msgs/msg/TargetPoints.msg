# SPDX-FileCopyrightText: 2026 Tönnies AI Solutions GmbH
# SPDX-License-Identifier: Apache-2.0
#
# Own message type of NeuroStun: designed and written by Tönnies AI Solutions GmbH, not copied or derived from
# another package. It only uses the standard ROS 2 types std_msgs/Header, builtin_interfaces/Time and
# geometry_msgs/Point.
#
# Target keypoint, nose and ears of ONE camera frame in one message (ids_2d_target_pub.py, ids_3d_target_pub.py).
# Like TargetPoint, plus the nose: the orientation target -> nose of the piglet (follow_target_head_orientation.py, follow_target_head_pose.py),
# plus the ears and whether the 3D detector also saw a hand or a gripper in the same frame.
# header.stamp    : capture time of the source camera frame
# header.frame_id : frame of all points
std_msgs/Header header

# time the points were computed (AI inference)
builtin_interfaces/Time inference_stamp

# target keypoint: the neck (--keypoint of the publishers, neck by default); only valid if neck_valid is true
# (ids_3d_target_pub.py also sends a frame with a hand but no neck: neck_valid false, hand_detected true; the
# followers do not follow a message without a neck, and brake while hand_detected comes)
bool neck_valid
geometry_msgs/Point neck

# nose of the same detection, calculated like neck; only valid if nose_valid is true
bool nose_valid
geometry_msgs/Point nose

# ears of the same detection (ids_3d_target_pub.py), calculated like neck; only valid if *_valid is true.
# ids_2d_target_pub.py: always false
bool left_ear_valid
geometry_msgs/Point left_ear
bool right_ear_valid
geometry_msgs/Point right_ear

# the 3D detector also found a hand / a gripper in the same camera frame (score >= its --det-thr).
# A hand stops the followers (ruckig/follow_target.py, HAND_HOLD).
# ids_2d_target_pub.py: always false (its detector has only the piglet's head)
bool hand_detected
bool gripper_detected
