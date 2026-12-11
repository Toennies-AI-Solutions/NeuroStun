# NeuroStun – Third-Party License Inventory

| | |
|---|---|
| Repository state | this release snapshot |
| Scope | Third-party content contained in this repository, and the external dependencies it uses but does not ship |

Entries marked "contained" are part of this repository. All other entries are installed separately by the user
and are listed for information only. See `NOTICE` for the attribution notice, `REUSE.toml` for the per-file
copyright and license data. This inventory
is not legal advice.

## Third-party content contained in this repository

### C-015 Files copied or modified from the FANUC ROS 2 driver and FANUC descriptions (contained)

- Licence: Apache License 2.0 (`Apache-2.0`); full text in `LICENSE` and `LICENSES/Apache-2.0.txt`
- Source: https://github.com/FANUC-CORPORATION/fanuc_driver (v2.4.0), https://github.com/FANUC-CORPORATION/fanuc_description (v2.3.0)
- Copyright / notice: 2025-2026, FANUC America Corporation; 2025-2026, FANUC CORPORATION (kept in the copied files) + changes by Tönnies AI Solutions GmbH, 2026
- How used: Launch files, YAML configuration and RViz layouts of the two cell packages; Active
- Attribution: Apache-2.0 Sec. 4: (a) licence copy: `LICENSE`; (b) modified files carry a change notice; (c) FANUC copyright notices kept; (d) FANUC ships no NOTICE file, the project `NOTICE` names the FANUC sources
- Note: The copied upstream files are byte-identical in fanuc_driver v2.3.0 and v2.4.0, so the attribution is correct for either version.

Files derived from FANUC (similarity measured line by line against the upstream file):

| File | FANUC original | Match | FANUC notice | Change notice |
|---|---|---|---|---|
| `env_packages/fanuc_lrmate200id_camera_wall_description/rviz/view_lrmate200id_wall_camera.rviz` | fanuc_description `fanuc_lrmate_description/rviz/view_lrmate.rviz` | modified (90 %) | original has none; named in the header | yes |
| `env_packages/fanuc_lrmate200id_camera_wall_moveit_config/config/kinematics.yaml` | fanuc_driver `fanuc_moveit_config/config/kinematics.yaml` | identical | SPDX header kept | not needed |
| `env_packages/fanuc_lrmate200id_camera_wall_moveit_config/config/moveit_controllers.yaml` | fanuc_driver `fanuc_moveit_config/config/moveit_controllers.yaml` | identical | SPDX header kept | not needed |
| `env_packages/fanuc_lrmate200id_camera_wall_moveit_config/config/ompl_planning.yaml` | fanuc_driver `fanuc_moveit_config/config/ompl_planning.yaml` | identical | SPDX header kept | not needed |
| `env_packages/fanuc_lrmate200id_camera_wall_moveit_config/config/ros2_controllers.yaml` | fanuc_driver `fanuc_hardware_interface/config/example_ros2_controllers.yaml` | modified (88 %) | original has none; named in the header | yes (header with change list) |
| `env_packages/fanuc_lrmate200id_camera_wall_moveit_config/launch/fanuc_mock_control.launch.py` | fanuc_driver `fanuc_hardware_interface/launch/fanuc_mock_control.launch.py` | modified (89 %) | SPDX header kept | yes |
| `env_packages/fanuc_lrmate200id_camera_wall_moveit_config/launch/fanuc_physical_control.launch.py` | fanuc_driver `fanuc_hardware_interface/launch/fanuc_physical_control.launch.py` | modified (92 %) | SPDX header kept | yes |
| `env_packages/fanuc_lrmate200id_camera_wall_moveit_config/launch/moveit_template.launch.py` | fanuc_driver `fanuc_moveit_config/launch/fanuc_moveit_template.launch.py` | modified (84 %) | SPDX header kept | yes |
| `env_packages/fanuc_lrmate200id_camera_wall_moveit_config/config/tracking_mock_ros2_control_macro.xacro` | fanuc_driver `fanuc_hardware_interface/config/6dof_robot_mock_ros2_control_macro.xacro` | modified (reduced to the mock system of this cell) | original has none; named in the header | yes |
| `env_packages/fanuc_lrmate200id_camera_wall_moveit_config/rviz/view_robot.rviz` | fanuc_driver `fanuc_moveit_config/rviz/view_robot.rviz` | modified (95 %) | original has none; named in the header | yes |

The FANUC robot model and meshes (`fanuc_lrmate_description`) are **not** contained. The cell URDF includes
them at build time with `$(find fanuc_lrmate_description)` (see C-151).

## Ruckig and code bundled in the Ruckig wheel

### C-020 Ruckig (Python wheel, Community Edition) 0.19.4

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2021 Lars Berscheid
- Source: https://github.com/pantor/ruckig
- How used: Python extension module (nanobind), statically linked libruckig + cloud client; Active
- Attribution: Keep copyright and permission notice in copies
- Note: Vendor states that the Community edition is not actively developed.

### C-021 cpp-httplib (bundled in Ruckig cloud client) 0.14.3

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2017 yhirose
- Source: https://github.com/yhirose/cpp-httplib
- How used: Header-only, statically compiled; Dormant (compiled in, not called)
- Attribution: Keep copyright and permission notice in copies

### C-022 nlohmann/json (bundled in Ruckig cloud client) 3.11.3

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2013-2022 Niels Lohmann
- Source: https://github.com/nlohmann/json
- How used: Header-only, statically compiled; Dormant (compiled in, not called)
- Attribution: Keep copyright and permission notice in copies

### C-023 nanobind (Python binding layer of Ruckig) not determined

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/wjakob/nanobind
- How used: Statically compiled; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Attribution gap belongs to the Ruckig wheel, not to this repository (the wheel is not redistributed).

### C-024 Ruckig (ROS 2 Jazzy package ros-jazzy-ruckig) 0.9.2-5noble

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2021 Lars Berscheid
- Source: https://github.com/pantor/ruckig
- How used: Shared library libruckig.so linked by libmoveit_trajectory_processing.so, libmoveit_ruckig_filter.so; Active
- Attribution: Keep copyright and permission notice in copies

### C-025 doctest (Ruckig source tree only) bundled in v0.19.4

- Licence: MIT License (`MIT`)
- Source: https://github.com/doctest/doctest
- How used: None for this repository; Not used
- Attribution: Keep copyright and permission notice in copies


## Python packages (uv.lock) - installed by users, not contained

### C-030 numpy 2.5.4

- Licence: Several licences (see expression) (`BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0`)
- Copyright / notice: NumPy Developers; bundles OpenBLAS, libgfortran, libquadmath (C-070..C-072)
- Source: https://pypi.org/project/numpy/2.5.4/
- How used: Python package with native extension(s); Active
- Attribution: Keep all bundled notices
- Note: Bundled native libraries see C-070..C-072.

### C-031 opencv-python 5.0.0.93

- Licence: Bundled libraries with weak-copyleft parts (`Apache-2.0 AND MIT AND LicenseRef-opencv-python-3rd-party`)
- Copyright / notice: OpenCV (Apache-2.0); packaging Copyright (c) Olli-Pekka Heinisuo (MIT); LICENSE-3RD-PARTY.txt (3617 lines)
- Source: https://pypi.org/project/opencv-python/5.0.0.93/
- How used: Python package with native extension(s); Active
- Attribution: Keep the wheel's third-party licence file
- Note: Wheel bundles Qt5 (LGPL), FFmpeg (LGPL), OpenSSL 1.1, libvpx, libaom, xcb (C-073..C-078). Only relevant on redistribution.

### C-032 onnxruntime-gpu 1.31.1

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) Microsoft Corporation; ThirdPartyNotices.txt
- Source: https://pypi.org/project/onnxruntime-gpu/1.31.1/
- How used: Python package; Active
- Attribution: Keep copyright and permission notice in copies
- Note: Telemetry (1DS) ON by default; verified at runtime: 3x DNS lookups of mobile.events.data.microsoft.com, persistent device ID. Extras [cuda,cudnn] pull NVIDIA proprietary packages.

### C-035 PyYAML 6.0.3

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2017-2021 Ingy dot Net, Copyright (c) 2006-2016 Kirill Simonov
- Source: https://pypi.org/project/PyYAML/6.0.3/
- How used: Python package; Active
- Attribution: Keep copyright and permission notice in copies

### C-041 matplotlib 3.11.2

- Licence: Matplotlib License (PSF-based) (`LicenseRef-Matplotlib`)
- Copyright / notice: Copyright (c) 2012- Matplotlib Development Team; bundles DejaVu and STIX fonts licences
- Source: https://pypi.org/project/matplotlib/3.11.2/
- How used: Python package with native extension(s); Active (analysis scripts only)
- Attribution: Keep copyright notice; summary of changes for derivative works

### C-042 scipy 1.18.1

- Licence: Several licences (see expression) (`BSD-3-Clause AND LicenseRef-scipy-bundled`)
- Copyright / notice: Copyright (c) 2001-2002 Enthought, Inc. 2003-, SciPy Developers; bundles Qhull, OpenBLAS, libgfortran
- Source: https://pypi.org/project/scipy/1.18.1/
- How used: Python package with native extension(s); Active
- Attribution: Keep all bundled notices
- Note: Bundled Qhull licence (COPYING_QHULL.txt) and GCC runtime (exception).

### C-043 colorama 0.4.6

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Copyright / notice: Copyright (c) 2010 Jonathan Hartley
- Source: https://pypi.org/project/colorama/0.4.6/
- How used: Python package with native extension(s); Not installed on Linux (Windows marker)
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Dependency of loguru on Windows only.

### C-044 contourpy 1.4.0

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Copyright / notice: Copyright (c) 2021-2025 ContourPy Developers
- Source: https://pypi.org/project/contourpy/1.4.0/
- How used: Python package with native extension(s); Transitive
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-045 cycler 0.12.1

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Copyright / notice: Copyright (c) 2015, matplotlib project
- Source: https://pypi.org/project/cycler/0.12.1/
- How used: Python package with native extension(s); Transitive
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-046 flatbuffers 25.12.19

- Licence: Apache License 2.0 (`Apache-2.0`)
- Copyright / notice: Google Inc. (metadata; no licence file in the wheel)
- Source: https://pypi.org/project/flatbuffers/25.12.19/
- How used: Python package; Transitive
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE
- Note: Wheel contains no licence file; licence from PyPI metadata only.

### C-047 fonttools 4.69.1

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2017 Just van Rossum; LICENSE.external
- Source: https://pypi.org/project/fonttools/4.69.1/
- How used: Python package with native extension(s); Transitive
- Attribution: Keep copyright and permission notice in copies

### C-048 kiwisolver 1.5.1

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Copyright / notice: Copyright (c) 2013-2025 Nucleic Development Team
- Source: https://pypi.org/project/kiwisolver/1.5.1/
- How used: Python package with native extension(s); Transitive
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-036 ids-shm 1.0.11 (Tönnies AI Solutions GmbH, not yet public)

- Licence: none stated yet; company code, to be released as open source separately (see README, "Separately developed dependency: ids_shm")
- Source: local wheel `/opt/ids_shm/ids_shm-1.0.11-py3-none-any.whl` (`pyproject.toml`); not on PyPI
- How used: Python package; Active (the 2D and 3D publishers, the 2D calibration and the 3D tools read the camera images through it)
- Dependencies: loguru (C-049), opencv-python (C-031), python-box (C-063), PyYAML (C-035)
- Note: The Apache-2.0 licence of this repository does not cover ids_shm. Until it is published with its own licence, external users cannot install the full dependency set.

### C-049 loguru 0.8.0

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2017 Delgan
- Source: https://pypi.org/project/loguru/0.8.0/
- How used: Python package; Transitive (via ids-shm)
- Attribution: Keep copyright and permission notice in copies

### C-050 nvidia-cublas 13.10.1.6 **PROPRIETARY**

- Licence: NVIDIA proprietary licence (cuDNN SLA / CUDA EULA) (`LicenseRef-NVIDIA-Proprietary`)
- Copyright / notice: NVIDIA Corporation
- Source: https://pypi.org/project/nvidia-cublas/13.10.1.6/
- How used: Python package with native extension(s); Transitive (onnxruntime-gpu[cuda,cudnn])
- Attribution: Per SLA/EULA
- Restrictions: Yes, under NVIDIA terms
- Note: CUDA 13 stack, pulled by onnxruntime-gpu extras.

### C-052 nvidia-cuda-nvrtc 13.5.37 **PROPRIETARY**

- Licence: NVIDIA proprietary licence (cuDNN SLA / CUDA EULA) (`LicenseRef-NVIDIA-Proprietary`)
- Copyright / notice: NVIDIA Corporation
- Source: https://pypi.org/project/nvidia-cuda-nvrtc/13.5.37/
- How used: Python package with native extension(s); Transitive
- Attribution: Per SLA/EULA
- Restrictions: Yes, under NVIDIA terms

### C-054 nvidia-cuda-runtime 13.5.37 **PROPRIETARY**

- Licence: NVIDIA proprietary licence (cuDNN SLA / CUDA EULA) (`LicenseRef-NVIDIA-Proprietary`)
- Copyright / notice: NVIDIA Corporation
- Source: https://pypi.org/project/nvidia-cuda-runtime/13.5.37/
- How used: Python package with native extension(s); Transitive
- Attribution: Per SLA/EULA
- Restrictions: Yes, under NVIDIA terms

### C-055 nvidia-cudnn-cu13 9.28.1.4 **PROPRIETARY**

- Licence: NVIDIA proprietary licence (cuDNN SLA / CUDA EULA) (`LicenseRef-NVIDIA-Proprietary`)
- Copyright / notice: NVIDIA Corporation; cuDNN SLA
- Source: https://pypi.org/project/nvidia-cudnn-cu13/9.28.1.4/
- How used: Python package with native extension(s); Transitive
- Attribution: Per SLA/EULA
- Restrictions: Yes, under NVIDIA terms

### C-056 nvidia-cufft 12.5.0.14 **PROPRIETARY**

- Licence: NVIDIA proprietary licence (cuDNN SLA / CUDA EULA) (`LicenseRef-NVIDIA-Proprietary`)
- Copyright / notice: NVIDIA Corporation
- Source: https://pypi.org/project/nvidia-cufft/12.5.0.14/
- How used: Python package with native extension(s); Transitive
- Attribution: Per SLA/EULA
- Restrictions: Yes, under NVIDIA terms

### C-057 nvidia-curand 10.4.5.25 **PROPRIETARY**

- Licence: NVIDIA proprietary licence (cuDNN SLA / CUDA EULA) (`LicenseRef-NVIDIA-Proprietary`)
- Copyright / notice: NVIDIA Corporation
- Source: https://pypi.org/project/nvidia-curand/10.4.5.25/
- How used: Python package with native extension(s); Transitive
- Attribution: Per SLA/EULA
- Restrictions: Yes, under NVIDIA terms

### C-058 nvidia-nvjitlink 13.5.37 **PROPRIETARY**

- Licence: NVIDIA proprietary licence (cuDNN SLA / CUDA EULA) (`LicenseRef-NVIDIA-Proprietary`)
- Copyright / notice: NVIDIA Corporation
- Source: https://pypi.org/project/nvidia-nvjitlink/13.5.37/
- How used: Python package with native extension(s); Transitive
- Attribution: Per SLA/EULA
- Restrictions: Yes, under NVIDIA terms

### C-059 packaging 26.3

- Licence: Apache License 2.0 (`Apache-2.0 OR BSD-2-Clause`)
- Copyright / notice: Donald Stufft and individual contributors
- Source: https://pypi.org/project/packaging/26.3/
- How used: Python package; Transitive
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE
- Note: Dual licence; either may be chosen.

### C-060 pillow 13.0.0

- Licence: CMU License (MIT-CMU) (`MIT-CMU AND LicenseRef-pillow-bundled`)
- Copyright / notice: Copyright (c) 1997-2011 Secret Labs AB, 1995-2011 Fredrik Lundh and contributors, 2010 Jeffrey A. Clark and contributors
- Source: https://pypi.org/project/pillow/13.0.0/
- How used: Python package with native extension(s); Transitive
- Attribution: Keep notice
- Note: Bundles freetype, harfbuzz, libjpeg, libtiff, libwebp, openjpeg, lcms2, zstd, brotli, liblzma, libpng, xcb (C-077); licences in its LICENSE file (1574 lines).

### C-061 protobuf 7.36.2

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Copyright / notice: Copyright 2008 Google Inc.
- Source: https://pypi.org/project/protobuf/7.36.2/
- How used: Python package with native extension(s); Transitive
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-062 pyparsing 3.3.3

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2003-2025 Paul McGuire
- Source: https://pypi.org/project/pyparsing/3.3.3/
- How used: Python package; Transitive
- Attribution: Keep copyright and permission notice in copies

### C-063 python-box 8.0.1

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2017-2025 Chris Griffith
- Source: https://pypi.org/project/python-box/8.0.1/
- How used: Python package with native extension(s); Transitive (via ids-shm)
- Attribution: Keep copyright and permission notice in copies

### C-064 python-dateutil 4.0.0

- Licence: BSD 3-Clause License (`BSD-3-Clause`; parts additionally available under Apache-2.0)
- Copyright / notice: Copyright 2017- Paul Ganssle, 2017- dateutil contributors
- Source: https://pypi.org/project/python-dateutil/4.0.0/
- How used: Python package with native extension(s); Transitive
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Dual-licensed parts (BSD-3/Apache-2.0).

### C-065 tzdata 2026.6

- Licence: Apache License 2.0 (`Apache-2.0`)
- Copyright / notice: Python Software Foundation (packaging); IANA data public domain
- Source: https://pypi.org/project/tzdata/2026.6/
- How used: Python package; Transitive
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-066 win32-setctime 1.2.1

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2019 Delgan
- Source: https://pypi.org/project/win32-setctime/1.2.1/
- How used: Python package; Not installed on Linux (Windows marker)
- Attribution: Keep copyright and permission notice in copies


## Native libraries bundled inside the Python wheels

### C-070 libgfortran (bundled in numpy, scipy, opencv-python wheels) 5.0.0 / 3.0.0

- Licence: GPL-3.0-or-later WITH GCC Runtime Library Exception 3.1 (`GPL-3.0-or-later WITH GCC-exception-3.1`)
- How used: Shared library inside wheel; Active
- Attribution: Keep notices

### C-071 libquadmath (bundled in numpy, scipy, opencv-python wheels) 0.0.0

- Licence: GNU Lesser General Public License 2.1 or later (`LGPL-2.1-or-later`)
- How used: Shared library inside wheel; Active
- Attribution: Keep notices; licence copy on distribution
- Note: Only relevant if wheels/binary images are redistributed.

### C-072 OpenBLAS (scipy-openblas, bundled) bundled

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- How used: Shared library inside wheel; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-073 Qt 5.15.19 (bundled in opencv-python wheel) 5.15.19

- Licence: GNU Lesser General Public License 3.0 (`LGPL-3.0-only`)
- How used: Shared libraries libQt5Core/Gui/Widgets/Test/XcbQpa inside wheel; Active
- Attribution: Keep notices; licence copy on distribution

### C-074 FFmpeg libraries (bundled in opencv-python wheel) libavcodec 62.28.101 et al.

- Licence: GNU Lesser General Public License 2.1 or later (`LGPL-2.1-or-later`)
- How used: Shared libraries inside wheel; Active
- Attribution: Keep notices; licence copy on distribution

### C-075 OpenSSL 1.1 (bundled in opencv-python wheel) 1.1

- Licence: OpenSSL License / SSLeay License (`OpenSSL`)
- How used: libssl/libcrypto inside wheel; Active
- Attribution: Keep notices; acknowledgement in advertising material
- Note: Licence compatible; OpenSSL 1.1 is end-of-life upstream (security, not licence).

### C-076 Video codecs libvpx, libaom, libavif (bundled in opencv-python / pillow) bundled

- Licence: BSD 2-Clause License (`BSD-2-Clause AND BSD-3-Clause`)
- How used: Shared libraries inside wheels; Active
- Attribution: Keep copyright notice and disclaimer (source and binary)

### C-077 Image libraries bundled in pillow (freetype, harfbuzz, libjpeg, libtiff, libwebp, openjpeg, lcms2, zstd, brotli, liblzma, libpng) bundled

- Licence: Several licences (see expression) (`(FTL OR GPL-2.0-or-later) AND MIT AND IJG AND libtiff AND BSD-3-Clause AND BSD-2-Clause AND Zlib AND libpng-2.0`)
- How used: Shared libraries inside pillow wheel; Active
- Attribution: Keep all bundled notices

### C-078 X11/xcb/xkbcommon libraries (bundled in opencv-python / pillow) bundled

- Licence: MIT License (`MIT AND X11`)
- How used: Shared libraries inside wheels; Active
- Attribution: Keep copyright and permission notice in copies

### C-079 1DS telemetry SDK, libcurl, mbedTLS (compiled into onnxruntime) per ORT 1.31.1

- Licence: Several licences (see expression) (`MIT AND curl AND Apache-2.0`)
- How used: Statically linked into libonnxruntime.so.1.31.1; Active
- Attribution: Keep all bundled notices
- Note: Licences of these parts per ThirdPartyNotices.txt not individually re-verified; the RED rating is for the data transmission.


## ROS 2 Jazzy - installed with apt, not contained

### C-080 rclpy 7.1.12

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/ros2/rclpy
- How used: Python import (ROS 2 Jazzy apt); Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-081 launch / launch_ros 3.4.12 / 0.26.13

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/ros2/launch
- How used: Python import; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-082 ament_index_python 1.8.4

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Python import; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-083 rosidl_runtime_py / rosidl_default_generators / rosidl_default_runtime 0.13.2 / 1.6.1

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Python import; code generation at build time; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-084 rosbag2_py 0.26.11

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/ros2/rosbag2
- How used: Python import; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-085 common_interfaces (std, geometry, sensor, trajectory, shape, visualization msgs) 5.3.8

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/ros2/common_interfaces
- How used: Python import of generated message classes; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-086 builtin_interfaces / rcl_interfaces 2.0.4

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Python import; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-087 tf2_ros / tf2_ros_py / tf2_geometry_msgs (geometry2) 0.36.23

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/ros2/geometry2
- How used: Python import; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-088 robot_state_publisher 3.3.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/ros/robot_state_publisher
- How used: Separate process (launched node); Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-089 urdf / urdfdom 2.10.1

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/ros2/urdf
- How used: Library used by robot_state_publisher / MoveIt; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-090 xacro 2.1.1

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/ros/xacro
- How used: Separate tool, called at launch; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-091 rviz2 / rviz_common / rviz_default_plugins (+ rviz_assimp_vendor) 14.1.24

- Licence: BSD 3-Clause Clear License (`BSD-3-Clause-Clear`)
- Source: https://github.com/ros2/rviz
- How used: Separate process; plugins loaded by RViz; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Uses Qt5 (C-097) and assimp (C-129).

### C-092 python_qt_binding 2.2.2

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/ros-visualization/python_qt_binding
- How used: Python import inside a separate GUI node; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Loads PyQt5 (GPL-3.0, C-096) or PySide2 (LGPL).

### C-093 joint_state_publisher_gui not installed on audit machine

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/ros/joint_state_publisher
- How used: Separate process; Optional (view launch only)
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-094 slider_publisher 2.5.0 (upstream ros2 branch)

- Licence: MIT License (`MIT`)
- Copyright / notice: Copyright (c) 2017 Olivier Kermorgant
- Source: https://github.com/oKermorgant/slider_publisher
- How used: Separate process; Optional (mock launch only)
- Attribution: Keep copyright and permission notice in copies

### C-095 rmw_fastrtps_cpp + eProsima Fast-DDS (default RMW) 8.4.4 / 2.14.4

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/eProsima/Fast-DDS
- How used: Shared libraries; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-096 PyQt5 (system package) 5.15.10

- Licence: GNU General Public License 3.0 (`GPL-3.0-only`)
- How used: Loaded by GUI helper nodes in their own process; never imported by repo code; Reachable (optional GUI nodes)
- Attribution: Keep notices; licence copy
- Note: No obligation for local use; becomes relevant only if a combined binary image is distributed.

### C-097 Qt 5 (system libraries used by RViz) 5.15.13

- Licence: GNU Lesser General Public License 3.0 (`LGPL-3.0-only OR GPL-2.0-or-later`)
- How used: Shared libraries (system); Active
- Attribution: Keep notices; licence copy on distribution

## ros2_control

### C-100 controller_manager 4.48.1

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/ros-controls/ros2_control
- How used: Separate process (ros2_control_node, spawner); Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-101 hardware_interface (incl. mock_components/GenericSystem) 4.48.1

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/ros-controls/ros2_control
- How used: Plugin loaded by controller_manager; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-102 controller_manager_msgs 4.48.1

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- How used: Python import; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-103 joint_trajectory_controller 4.42.1

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/ros-controls/ros2_controllers
- How used: Controller plugin; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-104 joint_state_broadcaster 4.42.1

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Controller plugin; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-105 forward_command_controller 4.42.1

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Controller plugin; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-106 force_torque_sensor_broadcaster not installed on audit machine

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Controller plugin; Declared only
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-107 control_msgs 5.10.0

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/ros-controls/control_msgs
- How used: Python import; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement


## MoveIt 2 and its libraries

### C-110 moveit_core 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: Shared libraries (move_group); Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-111 moveit_ros_move_group 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: Separate process (move_group); Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Services used: /check_state_validity, /compute_fk, /get_planning_scene; actions /move_action, /execute_trajectory.

### C-112 moveit_ros_planning (planning pipeline, planning scene monitor, trajectory processing) 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: Plugins inside move_group; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Request adapters and AddTimeOptimalParameterization / AddRuckigTrajectorySmoothing response adapters (ompl_planning.yaml).

### C-113 moveit_planners_ompl 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: Planner plugin (ompl_interface/OMPLPlanner); Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-114 OMPL 1.7.0

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/ompl/ompl
- How used: Shared library used by the OMPL plugin; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-115 moveit_kinematics (KDL kinematics plugin) 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: Kinematics plugin kdl_kinematics_plugin/KDLKinematicsPlugin; Active (default IK solver)
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-116 Orocos KDL (orocos_kdl_vendor) 1.5.x via vendor 0.5.2

- Licence: GNU Lesser General Public License 2.1 or later (`LGPL-2.1-or-later`)
- Source: https://github.com/orocos/orocos_kinematics_dynamics
- How used: Shared library dynamically linked by the KDL plugin; Active (through KDL plugin)
- Attribution: Keep notices; licence copy on distribution
- Note: Vendor package itself Apache-2.0; KDL library LGPL-2.1-or-later. No obligation unless binaries are distributed.

### C-117 kdl_parser 2.11.0

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/ros/kdl_parser
- How used: Shared library; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-119 moveit_simple_controller_manager / moveit_ros_control_interface (Ros2ControlManager) 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: Controller manager plugin; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-120 moveit_configs_utils (MoveItConfigsBuilder) 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: Python import in launch files; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-121 moveit_ros_visualization (moveit_rviz_plugin MotionPlanning) 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: RViz plugin; Active (RViz)
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-122 moveit_msgs 2.6.0

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit_msgs
- How used: Python import (GetStateValidity, MoveGroup, ...); Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-123 srdfdom 2.0.7

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/srdfdom
- How used: Shared library (SRDF parsing); Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-124 geometric_shapes 2.3.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/geometric_shapes
- How used: Shared library; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Links qhull, assimp, octomap.

### C-125 FCL (Flexible Collision Library) 0.7.0

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/flexible-collision-library/fcl
- How used: Shared library; Active (collision checking)
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Debian copyright: BSD-2/BSD-3/MIT parts.

### C-126 libccd 2.1

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/danfis/libccd
- How used: Shared library; Active (via FCL)
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: Debian copyright lists BSD-3 (+ LGPL-3 for non-library files).

### C-127 OctoMap 1.9.x

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/OctoMap/octomap
- How used: Shared library; Linked, octomap sensor plugins disabled
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-128 Qhull 2020.2

- Licence: Qhull License (`Qhull`)
- Source: http://www.qhull.org
- How used: Shared library libqhull_r.so.8.0; Active (via geometric_shapes)
- Attribution: Keep notice; acknowledge Qhull
- Note: Debian copyright: Qhull licence for the library.

### C-129 assimp 5.3.1

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/assimp/assimp
- How used: Shared library; Active (mesh loading)
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-130 Eigen 3.4.0

- Licence: Mozilla Public License 2.0 (`MPL-2.0`)
- Source: https://gitlab.com/libeigen/eigen
- How used: Header-only templates compiled into ROS binaries; Active (header-only, inside MoveIt/KDL)
- Attribution: Keep MPL notices in MPL files
- Note: Not distributed or modified by this repository.

### C-131 Boost 1.83

- Licence: Boost Software License 1.0 (`BSL-1.0`)
- Source: https://www.boost.org
- How used: Shared and header-only libraries; Active (inside MoveIt/OMPL)
- Attribution: Keep licence text in source copies (not required for binary-only)

### C-132 random_numbers / warehouse_ros 2.0.5 / 2.0.9

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/random_numbers
- How used: Shared libraries; Transitive
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-133 generate_parameter_library 0.7.6

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/PickNikRobotics/generate_parameter_library
- How used: Generated code inside binaries; Build/runtime of ros2_controllers and MoveIt
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-134 pilz_industrial_motion_planner 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: Config file only; Declared only (pilz_cartesian_limits.yaml, planner not loaded)
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-135 moveit_servo (incl. ruckig_filter) 2.12.4

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/moveit/moveit2
- How used: not used by this project (listed for completeness, installed with MoveIt)
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement
- Note: ruckig_filter uses ROS libruckig 0.9.2 without cloud client.


## FANUC ROS 2 driver and descriptions - built from source, not contained

### C-140 FANUC ROS 2 driver (fanuc_driver meta repository) v2.4.0

- Licence: Apache License 2.0 (`Apache-2.0`)
- Copyright / notice: 2025-2026, FANUC America Corporation; 2025-2026, FANUC CORPORATION (SPDX headers)
- Source: https://github.com/FANUC-CORPORATION/fanuc_driver
- How used: Separate ROS 2 packages; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-141 fanuc_hardware_interface v2.4.0

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/FANUC-CORPORATION/fanuc_driver
- How used: ros2_control SystemInterface plugin; repo xacro includes 6dof_robot_physical_ros2_control_macro.xacro; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE
- Note: Uses Stream Motion (J519) and RMI (R912) on the controller.

### C-142 fanuc_controllers (ScaledJointTrajectoryController, FanucGPIOController, FanucForceSensorBroadcaster, FanucRMIController) v2.4.0

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Controller plugins; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-143 fanuc_msgs v2.4.0

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Python import (RobotStatus, GetBoolIO, SetBoolIO); Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-144 rmi_msgs v2.4.0

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: ROS interfaces; Transitive
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-145 fanuc_libs (fanuc_client, stream_motion, rmi, gpio_config) v2.4.0

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Shared libraries of the driver; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE
- Note: Implements Stream Motion (UDP) and RMI (TCP 16001) clients.

### C-146 sockpp (submodule of fanuc_libs) v0.8.1-71-gafdeacb

- Licence: BSD 3-Clause License (`BSD-3-Clause`)
- Source: https://github.com/fpagliughi/sockpp 
- How used: Compiled into fanuc_libs; Active
- Attribution: Keep copyright notice and disclaimer (source and binary); no endorsement

### C-147 readerwriterqueue (submodule of fanuc_libs) v1.0.7-2-g211616e

- Licence: BSD 2-Clause License (`BSD-2-Clause`)
- Source: https://github.com/cameron314/readerwriterqueue 
- How used: Header-only; Active
- Attribution: Keep copyright notice and disclaimer (source and binary)

### C-148 reflect-cpp (submodule of fanuc_libs) incl. yyjson, ctre, enchantum v0.19.0-21-g2a0fdeab

- Licence: Several licences (see expression) (`MIT AND Apache-2.0 AND NOASSERTION`)
- Source: https://github.com/getml/reflect-cpp 
- How used: Compiled into fanuc_libs; vcpkg off by default; Active
- Attribution: Keep all bundled notices
- Note: Only relevant for whoever distributes FANUC driver binaries; this repository does not.

### C-149 yaml-cpp (submodule of fanuc_libs) 0.8.0-74-g2f86d13

- Licence: MIT License (`MIT`)
- Source: https://github.com/jbeder/yaml-cpp 
- How used: Compiled into fanuc_libs; Active
- Attribution: Keep copyright and permission notice in copies

### C-150 fanuc_moveit_config v2.4.0

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Template; files copied into C-015; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-151 fanuc_description / fanuc_lrmate_description (URDF macro, COLLADA meshes, RViz template) v2.3.0

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/FANUC-CORPORATION/fanuc_description 
- How used: xacro include $(find fanuc_lrmate_description)/urdf/lrmate200id_urdf_macro.xacro; meshes loaded by RViz/MoveIt; Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE
- Note: Robot meshes may be redistributed under Apache-2.0 by FANUC's terms; this repository does not contain them.


## Vendor software, firmware and trademarks (proprietary, not covered by Apache-2.0)

### C-152 FANUC controller software (R-30iB Plus / Mate Plus / Mini Plus) V9.40P/81+ (Mini Plus V9.40P/77+) per driver docs; repo README: V10.10P/26 **PROPRIETARY**

- Licence: FANUC proprietary controller software / option licence (`LicenseRef-FANUC-Proprietary`)
- How used: Network peer (Stream Motion UDP, RMI TCP); Required for physical robot operation
- Attribution: n/a
- Note: Assessed separately: not part of the repository and does not prevent the Apache-2.0 release. Not inspected (no robot tests).

### C-153 FANUC software option J519 Stream Motion - **PROPRIETARY**

- Licence: FANUC proprietary controller software / option licence (`LicenseRef-FANUC-Proprietary`)
- How used: UDP stream of joint targets from fanuc_hardware_interface; Required for ROS motion control (motion_control:=1)
- Attribution: n/a

### C-154 FANUC software option R912 Remote Motion Interface (RMI) - **PROPRIETARY**

- Licence: FANUC proprietary controller software / option licence (`LicenseRef-FANUC-Proprietary`)
- How used: TCP 16001 JSON protocol (driver + tools/actual_position.py); Required (driver, fanuc_rmi_controller, tools/actual_position.py)
- Attribution: n/a

### C-155 FANUC software option S636 External Control Package - **PROPRIETARY**

- Licence: FANUC proprietary controller software / option licence (`LicenseRef-FANUC-Proprietary`)
- How used: -; Alternative
- Attribution: n/a

### C-156 FANUC trademarks ('FANUC', 'LR Mate') -

- Licence: Trademark (not a copyright licence) (`NOASSERTION`)
- How used: -; Descriptive use
- Attribution: Do not imply endorsement

### C-157 FANUC RMI protocol (implemented directly in tools/actual_position.py) - **PROPRIETARY**

- Licence: FANUC proprietary controller software / option licence (`NOASSERTION`)
- How used: Own Python socket client (TCP 16001 -> returned port), JSON commands; Active (tool + calibration script)
- Attribution: n/a
- Note: Implementing a documented network protocol is normally not a copyright issue; requires the R912 option on the controller.

### C-162 NVIDIA GPU driver not determined **PROPRIETARY**

- Licence: NVIDIA proprietary licence (cuDNN SLA / CUDA EULA) (`LicenseRef-NVIDIA-Proprietary`)
- How used: Kernel/user-mode driver used by CUDA; Required only for the CUDA/TensorRT execution providers
- Attribution: Per SLA/EULA

### C-163 NVIDIA TensorRT (TensorRT execution provider) not in uv.lock **PROPRIETARY**

- Licence: NVIDIA proprietary licence (cuDNN SLA / CUDA EULA) (`LicenseRef-NVIDIA-Proprietary`)
- How used: Loaded by libonnxruntime_providers_tensorrt.so if device 'tensorrt' is selected; Optional (onnx_base_runner.py:52)
- Attribution: Per SLA/EULA


## Models, datasets and tools (not contained)

### C-098 ament_cmake / colcon (build tools) 2.5.6

- Licence: Apache License 2.0 (`Apache-2.0`)
- How used: Build tool (not part of runtime); Active
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE

### C-172 MMDetection / MMPose (training frameworks, RTMDet / RTMPose architectures) main

- Licence: Apache License 2.0 (`Apache-2.0`)
- Source: https://github.com/open-mmlab/mmdetection
- How used: None at runtime; Not used at runtime
- Attribution: Sec. 4: licence copy, keep notices, mark modified files, pass on NOTICE
