# SPDX-FileCopyrightText: 2026 Tönnies AI Solutions GmbH
# SPDX-License-Identifier: Apache-2.0
#
# Own message type of NeuroStun: designed and written by Tönnies AI Solutions GmbH, not copied or derived from
# another package. It only uses the standard ROS 2 types std_msgs/Header, builtin_interfaces/Time and
# geometry_msgs/Point.
#
# Target keypoint and nose of ONE camera frame in one message (ids_2d_target_pub.py, ids_3d_target_pub.py).
# Like TargetPoint, plus the nose: the orientation target -> nose of the marten (follow_target_orientation.py).
# header.stamp    : capture time of the source camera frame
# header.frame_id : frame of both points
std_msgs/Header header

# time the points were computed (AI inference)
builtin_interfaces/Time inference_stamp

# target keypoint (neck by default)
geometry_msgs/Point point

# nose of the same detection, calculated like point; only valid if nose_valid is true
bool nose_valid
geometry_msgs/Point nose
