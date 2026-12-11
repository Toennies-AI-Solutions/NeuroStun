# SPDX-FileCopyrightText: 2026 Tönnies AI Solutions GmbH
# SPDX-License-Identifier: Apache-2.0
#
# Own message type of NeuroStun: designed and written by Tönnies AI Solutions GmbH, not copied or derived from
# another package. It only uses the standard ROS 2 types std_msgs/Header, builtin_interfaces/Time and
# geometry_msgs/Point.
#
# header.stamp    : capture time of the source camera frame
# header.frame_id : frame of the point
std_msgs/Header header

# time the target point was computed (AI inference)
builtin_interfaces/Time inference_stamp

geometry_msgs/Point point
