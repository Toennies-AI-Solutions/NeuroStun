<div align="center">

# NeuroStun

**AI vision that guides a robot to a moving animal in real time: the first step towards vision-based, AI-assisted stunning**

![Developed by Tönnies AI](https://img.shields.io/badge/developed%20by-T%C3%B6nnies%20AI-0A4D8C)
[![Status](https://img.shields.io/badge/status-research%20prototype-orange)](#roadmap)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)

[![Python](https://img.shields.io/badge/python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt%202-2.12-5A9BD5)](https://moveit.ai/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04%20LTS-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![uv](https://img.shields.io/badge/env-uv-DE5FE9?logo=uv&logoColor=white)](https://docs.astral.sh/uv/)

[![ONNX Runtime](https://img.shields.io/badge/ONNX%20Runtime-1.31%20GPU-005CED?logo=onnx&logoColor=white)](https://onnxruntime.ai/)
[![CUDA](https://img.shields.io/badge/CUDA-13-76B900?logo=nvidia&logoColor=white)](https://developer.nvidia.com/cuda-toolkit)
[![OpenCV](https://img.shields.io/badge/OpenCV-5.0-5C3EE8?logo=opencv&logoColor=white)](https://opencv.org/)
[![NumPy](https://img.shields.io/badge/NumPy-2.5-013243?logo=numpy&logoColor=white)](https://numpy.org/)
[![Ruckig](https://img.shields.io/badge/Ruckig-0.19-2E7D32)](https://github.com/pantor/ruckig)

[![Robot](https://img.shields.io/badge/robot-FANUC%20LR%20Mate%20200iD-FFD700)](https://www.fanuc.eu/)
[![Cameras](https://img.shields.io/badge/cameras-IDS%202D%20%2B%203D-00A0E3)](https://www.ids-imaging.com/)

</div>

---

## About this project

This repository is published by Tönnies AI Solutions GmbH as part of a project of the
Bernd Tönnies Stiftung (Bernd Tönnies Foundation), Bielefeld. It contains the open-source software for
**AI-assisted electrical group stunning**, a new stunning method the foundation is developing. The project is
described on the foundation's website:
[Alternative stunning method: electrical](https://berndtoenniesstiftung.de/projekte/tierwohl/alternative-betaeubungsmethode-elektro)
(in German).

### Background

The stunning methods in use today, gas stunning and electrical stunning, each have advantages and drawbacks.
Electrical stunning takes effect within milliseconds, but the animals have to be separated for it, and being driven
to the stunner is stressful for them. Gas stunning avoids this stress because the animals are stunned in groups.
With gas, however, the well-known aversive reactions and vocalisations can be observed.

### The method

To combine the strengths of both approaches, the Bernd Tönnies Stiftung is developing AI-assisted electrical group
stunning. Up to four animals are led into a stunning room together. There, robots place electrical stunning tongs
precisely on an animal's head and position the electrodes, based on the real-time evaluation of several sensor
systems.

The method brings together the fast onset of electrical stunning and the lower stress of handling and stunning
animals in a group. The animals no longer have to be held in place or separated, and the distressing induction phase
of gas stunning, with its vocalisations and aversive reactions, would no longer occur. Recent advances in artificial
intelligence make this approach possible.

### Free for everyone

The foundation deliberately chose not to patent the method. Instead, it registered it as a utility model
(Gebrauchsmuster) that anyone may use free of charge. With this repository, the foundation releases the software for
detecting the animal's head and controlling the robot as open source. As a non-profit foundation committed to animal
welfare, it wants to help move the field forward, not earn money from it.

The utility model is available as a PDF on the
[project page](https://berndtoenniesstiftung.de/projekte/tierwohl/alternative-betaeubungsmethode-elektro) (in German).

## Our part

NeuroStun is developed by Tönnies AI Solutions GmbH, Bielefeld, and is the first
open-source software component of the Bernd Tönnies Stiftung's project. The challenge is this: the stunning tongs
have to be placed at exactly the right spot on the animal's head, and the animal does not stand still. Our long-term
goal is **vision-based, AI-assisted stunning**. Cameras and neural networks detect the animal and locate its head in
real time, and a robot follows the movement and places the stunning tongs precisely, without the animal having to be
held in place.

We are starting small. NeuroStun first solves the core problem: **detecting a moving target and following it in real
time**. A robot arm with a 3D camera holds a constant distance of 300 mm above the neck of a moving animal. It is
guided by 2D and 3D vision, a custom inverse kinematics solver and jerk-limited motion control. At present, the target
is a piglet dummy moved by hand through the robot cell. The same pipeline will then be extended to a live piglet,
and later to a larger robot arm and a full-grown pig.

## Roadmap

| Stage | Target | Robot | Status |
|:---:|---|---|---|
| **1** | Piglet dummy, moved by hand | FANUC LR Mate 200iD, wall-mounted lab cell | 🟢 **in progress: this repository** |
| **2** | Live piglet | to be decided | ⚪ planned |
| **3** | Full-grown pig | larger industrial robot arm | ⚪ end goal |

## To-do

Coming soon:

- [ ] **Publish `ids_shm` as open source.** It is the shared-memory access to the IDS cameras that both publishers
  and the 2D calibration read their images through. It will be published as a separate open-source package; then
  `pyproject.toml` will point to its public source. Until then it is installed from a local wheel (`/opt/ids_shm`).

## What it does

Two ceiling cameras watch the whole table, and a 3D camera on the robot flange looks down on the animal. Neural
networks find the animal's head and its keypoints (ears, nose, neck) in every frame, and the follower moves the 3D
camera so that it stays 300 mm straight above the neck.

| Use case | Script | Behaviour |
|---|---|---|
| **A: following** | `ruckig/follow_target.py` | keeps the camera 300 mm above the neck |
| **B: following + orientation** | `ruckig/follow_target_head_orientation.py` | also turns the camera so the nose is always at the top of the image |
| **B + Kalman** | `ruckig_kalman/follow_target_orientation.py` | B with a Kalman filter on the 3D points |
| **C: head pose** | `ruckig/follow_target_head_pose.py` | B, and the camera also tilts with the head: straight down while the animal stands normally, towards the face when it lowers its head, over the back when it lifts it; the camera stays aimed at the neck from 300 mm |

- **Hand in the image:** the 3D detector also finds hands. While a hand is in the flange camera's image, the robot
  stops.
- **Lasers on the flange** (B and C): a red laser is on while the robot follows. A green one replaces it once the
  animal stands still and the camera axis is on its neck.

## Demo

https://github.com/user-attachments/assets/3a433405-0e60-469a-a297-6daaf9cd4b00

*[Open the video](docs/media/benchmarkingv1.mp4) (MP4, 62 s, real time).*

This 62-second recording was taken in the lab cell in December 2026. A synthetic resin pig is moved by hand along a
rod across the table, while the robot holds the flange camera and a prototype pair of pliers 300 mm above its neck.
Both halves show the same moment:

- **Top: replay of the recorded run.** [`debug/make_video.py`](debug/make_video.py) renders it from the rosbag.
  - Top view of the table: the camera's position (green) and the target points the follower received.
  - Speed, acceleration and jerk of the camera in x-y: the trajectory Ruckig planned (orange) and what the robot
    actually did (green).
  - Underneath, the live images of both publishers with their detections: the two ceiling cameras (2D) and the
    flange camera (3D, head box and keypoints).
- **Bottom: phone video of the cell from the side.** It was synchronised to the replay afterwards by matching the
  motion in both videos (accurate to about ±0.05 s, limited by the replay's 10 fps).

The earlier run with the stuffed marten of the first tests (75 s) is still available:
[open the video](https://github.com/user-attachments/assets/8ea5c0eb-b009-439d-bd7f-66d923c1fb43).

## How it works

```mermaid
flowchart LR
    C2["2× 2D ceiling cameras<br/>IDS GV-51FxCP-C"] --> P2["2D publisher<br/>RTMDet + RTMPose"]
    C3["3D flange camera<br/>IDS Nion"] --> P3["3D publisher<br/>RTMDet + RTMPose"]
    P2 -- "/target_point_2d" --> F["Follower<br/>filter · IK · Ruckig"]
    P3 -- "/target_point_3d" --> F
    F --> D["ros2_control<br/>FANUC driver"] --> R["FANUC<br/>LR Mate 200iD"]
```

1. **Detect.** Each publisher runs its own RTMDet-s head detector and RTMPose-l keypoint model (4 keypoints:
   right ear, left ear, nose, neck) with ONNX Runtime on CUDA, one pair for the RGB ceiling cameras and one for the
   IR image of the flange camera; the 3D detector also finds hands and the gripper, which are never followed. The ceiling cameras give the coarse position over
   the whole table; the flange camera gives the precise 3D neck position from its depth image.
2. **Estimate.** The 3D points are transformed into the robot frame with the hand-eye calibration of the flange
   camera. A One-Euro filter smooths them: strongly while the target stands still, hardly while it moves. The
   Kalman version uses a Kalman filter on position and velocity instead.
3. **Plan.** An analytic inverse kinematics for the wall-mounted robot computes the joint angles for a camera
   pose 300 mm above the neck. It never flips the wrist, keeps a margin to the joint limits and tilts the tool a
   little near the wrist singularity, so the robot never has to spin round.
4. **Move.** [Ruckig](https://github.com/pantor/ruckig) turns every new goal into a jerk-limited trajectory.
   The robot also gets the target's velocity and moves along with it instead of always catching up.

### System overview

[![NeuroStun system overview: cell hardware, 2D and 3D inference pipelines on the GPU, and motion planning from target to robot joints](docs/media/system_overview.drawio.svg)](docs/media/system_overview.drawio.svg)

*Click the diagram to enlarge it. The source is a draw.io file: open
[`docs/media/system_overview.drawio.svg`](docs/media/system_overview.drawio.svg) in draw.io to edit it.*

- **Left: the cell.**
  - The FANUC LR Mate hangs on the wall above the table, which is split into four quadrants (Q1 to Q4).
  - RGB ceiling cameras (IDS GV-51FxCP-C, ~20 fps) look straight down; each one covers a quadrant, with some overlap.
  - The 3D time-of-flight camera (IDS Nion, ~30 fps) sits on the robot's end effector.
  - All cameras are connected over PoE to a 4-port 2.5G PoE+ PCIe card in the desktop PC (NVIDIA RTX 5080).
  - The PC talks to the robot's control cabinet over Ethernet.
  - The card has four ports and one of them goes to the 3D camera, so fewer than four ceiling cameras are connected
    today (proof of concept).
- **Top right: two inference pipelines on the same GPU.** Each has its own ONNX Runtime session with the RTMDet
  detector and the RTMPose keypoint model.
  - The **2D pipeline** runs the frames of all ceiling cameras as one batch (~13 ms). The resulting pixel target is
    projected onto the table plane to give an estimated 3D target.
  - The **3D pipeline** runs on the flange camera's grey intensity image (Mono8, ~5 ms). Its depth image (uint16)
    turns the keypoint into a measured 3D target.
- **Bottom right: from target to motion.**
  - A decision tree picks the target to follow: the measured 3D target when the flange camera sees the animal,
    otherwise the estimate from the ceiling cameras.
  - The inverse kinematics turns the resulting XYZ goal into the six joint angles J1 to J6.
  - Ruckig plans a jerk-limited trajectory to them, limiting position, velocity, acceleration and jerk.
  - The trajectory goes to the robot's controller.

### Approximate numbers (lab cell, December 2026)

| | |
|---|---|
| Camera distance above the neck | 300 mm |
| Lag behind the target | ~0.1 s |
| Hand-eye calibration of the 3D camera | reprojection error ~1.6 px, marker position ~1.3 mm (mean) |
| Tests | 16 unit tests: inverse kinematics, Kalman filter, follower math (no robot needed) |

## Tech stack

| Area | Used |
|---|---|
| **Robot** | FANUC LR Mate 200iD (6 axes), wall-mounted under the cross beam of a portal frame |
| **Cameras** | 2× IDS GV-51FxCP-C (2D, on the ceiling), 1× IDS Nion (3D, on the flange) |
| **Compute** | Linux PC with an NVIDIA GPU (developed on an RTX 5080) |
| **OS** | Ubuntu 24.04 LTS |
| **Robotics** | ROS 2 Jazzy, MoveIt 2 (2.12), ros2_control (4.48), FANUC ROS 2 driver (v2.4.0) |
| **Language** | Python 3.12 (the system Python of ROS 2 Jazzy; `rclpy` is built for it) |
| **Environment** | [uv](https://docs.astral.sh/uv/): one `.venv` for the whole repository (`pyproject.toml`, `uv.lock`) |
| **Vision models** | RTMDet-s (head detection; the 3D one also finds hands and the gripper) and RTMPose-l (keypoints), one pair for the RGB ceiling cameras and one for the flange camera's IR image, OpenMMLab architectures, trained in-house, exported to ONNX |
| **Inference** | ONNX Runtime GPU 1.31.1 with CUDA 13 and cuDNN 9, OpenCV 5.0, NumPy 2.5 |
| **Camera SDKs** | `ids_shm` (shared-memory frames of all cameras), IDS peak (camera access inside `ids_shm`) |
| **Motion** | Ruckig 0.19.4 (jerk-limited trajectories), own analytic inverse kinematics |
| **Analysis** | Matplotlib, SciPy, rosbag2 |

## Repository structure

| Folder | Content |
|---|---|
| [`ids_publishers/`](ids_publishers/) | 2D and 3D target publishers (inference, models) |
| [`ruckig/`](ruckig/) | the followers: `follow_target.py`, `follow_target_head_orientation.py`, `follow_target_head_pose.py` |
| [`ruckig_kalman/`](ruckig_kalman/) | orientation follower with a Kalman filter (`kalman.py`) |
| [`kinematics/`](kinematics/) | analytic inverse kinematics `inverse_kinematics_wall.py` |
| [`env_packages/`](env_packages/) | ROS 2 packages: cell model (URDF), MoveIt config, `custom_msgs` |
| [`camera_calibration/`](camera_calibration/) | hand-eye calibration of the 3D camera, calibration of the 2D ceiling cameras; the shipped YAML files are templates and example values, not a calibration of your cell |
| [`tests/`](tests/) | unit tests (no robot needed) |
| [`debug/`](debug/) | analysis of recorded runs: plots, metrics, replay videos |
| [`tools/`](tools/) | helpers: robot pose, 3D camera capture, reach view |
| [`docs/`](docs/) | [`RUNNING.md`](docs/RUNNING.md): the full guide for the real robot |
| [`config.yaml`](config.yaml) | settings of your robot cell: robot, table, cameras, detection, following, and how `follow.sh` starts |
| [`follow.sh`](follow.sh) | starts and stops the whole system in terminal tabs |

## Running it

New here? **[docs/GETTING_STARTED.md](docs/GETTING_STARTED.md)** takes you step by step from a fresh PC to a first
run in simulation (no robot, no camera needed), then to the cameras and the real robot.

NeuroStun runs on a real robot cell (the robot moves on its own), so the setup, the start and stop procedure and
the safety checks are described step by step in **[docs/RUNNING.md](docs/RUNNING.md)**.

## Third-party software

NeuroStun is open source under Apache-2.0 and may be used commercially, including in proprietary products,
under the terms of that license. Most of its dependencies are open source too: ROS 2, MoveIt 2, OpenCV,
ONNX Runtime, Ruckig, NumPy, SciPy and Matplotlib, under licenses such as Apache-2.0, BSD and MIT.

Some hardware-related dependencies are **proprietary** and are **not included in this repository**.
Users must obtain the required hardware, install the proprietary software separately and comply with the
applicable vendor license terms. Download availability does not imply unrestricted use or redistribution rights.

| Software | Vendor | What NeuroStun uses it for | How you get it |
|---|---|---|---|
| [IDS peak SDK](https://en.ids-imaging.com/download-peak.html) | IDS Imaging Development Systems | Camera driver and runtime that `ids_shm` uses for the 3D flange camera (IDS Nion) and the 2D ceiling cameras; NeuroStun does not use it directly | Obtain compatible IDS cameras and install IDS peak from the IDS website; its Python packages (`ids-peak`, `ids-peak-ipl`, `ids-peak-icv`, `ids-peak-common`) come from PyPI with `uv sync` as dependencies of `ids_shm` |
| [NVIDIA CUDA](https://developer.nvidia.com/cuda-toolkit) 13 and cuDNN 9 | NVIDIA | Running the detection and keypoint models on the GPU (ONNX Runtime) | Obtain a compatible NVIDIA GPU and install the NVIDIA GPU driver; the CUDA and cuDNN libraries come from PyPI with `uv sync` |
| [FANUC controller software options](https://fanuc-corporation.github.io/fanuc_driver_doc/main/docs/quick_start/quick_start.html) | FANUC | Connection to a physical robot controller | Obtain the robot, controller and required paid software options separately from FANUC or an authorised supplier |

- The IDS license allows the IDS peak software to be used only with IDS cameras, subject to its other conditions.
- Without an NVIDIA GPU the models also run on the CPU (`--device cpu`), but more slowly. The current Python
  dependency configuration still installs `onnxruntime-gpu` with CUDA and cuDNN dependencies; a separate CPU-only
  installation configuration is not provided.
- Both publishers read the camera images through `ids_shm`, a shared-memory package developed by
  Tönnies AI. It will be published as a separate open-source package; until then it is installed from a local
  wheel and is not part of this repository.

License details of the dependencies, copyleft components, models, telemetry and safety: see
[License](#license).

## Documentation

| Topic | Where |
|---|---|
| Getting started: installation, first run in simulation, setting up your cell | [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md) |
| Running on the real robot, follower options, plots and videos | [docs/RUNNING.md](docs/RUNNING.md) |
| Follower in detail (deadband, 2D/3D switching, `--target-velocity`, wrist singularity) | [ruckig/README.md](ruckig/README.md) |
| Target publishers and models | [ids_publishers/README.md](ids_publishers/README.md) |
| Camera calibration | [camera_calibration/README.md](camera_calibration/README.md) |
| Cell model and MoveIt config | [env_packages/](env_packages/) |

## Acknowledgements

NeuroStun builds on the work of these projects:

| Project | What NeuroStun uses it for |
|---|---|
| [FANUC ROS 2 Driver](https://github.com/FANUC-CORPORATION/fanuc_driver) | Connection to the robot controller (ros2_control hardware interface); base of our MoveIt config and launch files |
| [FANUC description](https://github.com/FANUC-CORPORATION/fanuc_description) | Robot model (URDF) and meshes of the LR Mate 200iD |
| [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/) | Communication between cameras, follower and robot |
| [MoveIt 2](https://moveit.ai/) | Collision check of every motion against the cell (table, portal frame), RViz visualisation |
| [ros2_control](https://control.ros.org/) | `joint_trajectory_controller`, which executes the follower's trajectories |
| [Ruckig](https://github.com/pantor/ruckig) | Jerk-limited trajectories |
| [RTMDet](https://github.com/open-mmlab/mmdetection/tree/main/configs/rtmdet) ([paper](https://arxiv.org/abs/2212.07784)), [MMDetection](https://github.com/open-mmlab/mmdetection) | Architecture of the head detector |
| [RTMPose](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose) ([paper](https://arxiv.org/abs/2303.07399)), [MMPose](https://github.com/open-mmlab/mmpose) | Architecture of the keypoint model |
| [ONNX Runtime](https://onnxruntime.ai/) | Running the models on the GPU |
| [OpenCV](https://opencv.org/) | Image processing, calibration, camera windows |
| [NumPy](https://numpy.org/), [SciPy](https://scipy.org/), [Matplotlib](https://matplotlib.org/) | Math, calibration, plots of recorded runs |
| [IDS peak](https://en.ids-imaging.com/download-peak.html) | Camera access inside `ids_shm` |
| [uv](https://docs.astral.sh/uv/) | Python environment |

## License

Copyright 2026 Tönnies AI Solutions GmbH, Bielefeld, Germany.

NeuroStun is licensed under the [Apache License 2.0](LICENSE).

Commercial use, modification, redistribution and integration into proprietary
or closed-source products are permitted under the terms of Apache-2.0.
No license fees or royalties are payable to Tönnies AI Solutions GmbH for
the rights granted under this license. When redistributing the licensed work
or derivative works, comply with Section 4 of Apache-2.0, including its
applicable license, attribution and modification notice requirements.

Some configuration, launch and RViz files in `env_packages/` are copied or
modified from the [FANUC ROS 2 driver](https://github.com/FANUC-CORPORATION/fanuc_driver)
and [FANUC descriptions](https://github.com/FANUC-CORPORATION/fanuc_description),
which are also licensed under Apache-2.0. Applicable original copyright and
attribution notices and notices of modifications must be preserved.

External dependency packages are installed separately by the user (through
`uv sync`, ROS 2 apt packages or the respective vendor) and remain subject
to their own licenses. The Apache-2.0 license does not grant additional rights
to third-party proprietary software, hardware, firmware, external model
weights or trademarks.

The sections below summarise the relevant third-party licenses. A detailed
inventory is available in
[docs/licenses/THIRD_PARTY_LICENSES.md](docs/licenses/THIRD_PARTY_LICENSES.md).
Consult the license texts and notices accompanying the actual dependency
versions installed or distributed; the inventory is not a substitute for them.

### Open-source dependencies

**Python packages** (`pyproject.toml`, `uv.lock`)

| Package | License |
|---|---|
| [Ruckig](https://github.com/pantor/ruckig) 0.19.4 (Community Edition) | MIT |
| [NumPy](https://numpy.org) | BSD-3-Clause (and other permissive licenses for bundled parts) |
| [SciPy](https://scipy.org) | BSD-3-Clause |
| [OpenCV](https://github.com/opencv/opencv-python) (`opencv-python`) | Apache-2.0 / MIT (additional licenses for bundled components) |
| [ONNX Runtime](https://github.com/microsoft/onnxruntime) (`onnxruntime-gpu`) | MIT |
| [Matplotlib](https://matplotlib.org) | Matplotlib License (BSD-style) |
| PyYAML | MIT |
| Transitive: contourpy, cycler, kiwisolver, protobuf | BSD-3-Clause |
| Transitive: fonttools, pyparsing, loguru, python-box | MIT |
| Transitive: flatbuffers, tzdata, packaging, python-dateutil | Apache-2.0 (packaging also BSD-2-Clause, python-dateutil also BSD-3-Clause) |
| Transitive: Pillow | MIT-CMU |

**Ruckig Community Edition**

NeuroStun uses the MIT-licensed
[Ruckig Community Edition](https://github.com/pantor/ruckig),
pinned to version `0.19.4` in `pyproject.toml`.

- Commercial use, modification and redistribution are permitted under
  the MIT license, subject to its copyright and license notice requirements.
- The current implementation does not require the proprietary Ruckig Pro
  edition or Ruckig cloud services. No Ruckig Pro license is required for
  the Community Edition functionality used by NeuroStun.
- Do not add intermediate waypoints (`intermediate_positions`). In the
  Community wheel they are sent to the Ruckig cloud API over plain HTTP, and
  no terms of use for that service were found. NeuroStun never sets them.
- Suitability for an industrial or safety-critical application must be
  assessed independently of the software license.

**ROS 2 and robot software** (installed separately)

| Component | License |
|---|---|
| [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/) (rclpy, launch, tf2, messages, rviz2, robot_state_publisher) | Apache-2.0 / BSD-3-Clause |
| [MoveIt 2](https://moveit.ai) 2.12 (incl. OMPL, Ruckig smoothing) | BSD-3-Clause |
| [ros2_control](https://control.ros.org) | Apache-2.0 |
| [FANUC ROS 2 driver](https://github.com/FANUC-CORPORATION/fanuc_driver) and [descriptions](https://github.com/FANUC-CORPORATION/fanuc_description) | Apache-2.0 |

**Copyleft components inside these dependencies.** A few libraries that come
with the dependencies above are not permissively licensed:

- Orocos KDL (used by MoveIt and robot_state_publisher): LGPL-2.1-or-later
- FFmpeg and Qt 5, bundled in the `opencv-python` wheel: LGPL-2.1-or-later / LGPL-3.0
- libquadmath and libgfortran, bundled in the NumPy/SciPy wheels:
  LGPL-2.1-or-later / GPL-3.0 with GCC Runtime Library Exception
- PyQt5 (only for the optional joint slider GUI, started as a separate process): GPL-3.0
- Eigen (header-only, used by MoveIt): MPL-2.0

These components retain their respective licenses. Their use as external
dependencies does not, by itself, change the Apache-2.0 license of
NeuroStun's own source code.

Commercial use of these components is permitted under their respective
license terms. Additional obligations may arise when modifying, combining
or redistributing these components, for example as part of a Docker image,
a preinstalled robot PC or a commercial product.

Distributors are responsible for complying with the applicable license
conditions, including copyright notices, license texts, corresponding
source code, source code offers and relinking requirements where applicable.
The precise obligations depend on the actual components, builds, licenses
and manner of integration and distribution.

### Proprietary dependencies and vendor licenses

Some dependencies are proprietary and are **not** open source. NeuroStun does
not include or redistribute the proprietary vendor binaries or controller
firmware. Users must obtain these separately under the applicable vendor
license terms. Commercial use of NeuroStun does not waive any requirements
of those licenses. The summaries below are informational; the terms applicable
to the installed versions and any individual vendor agreements govern.

**NVIDIA CUDA and cuDNN** (`nvidia-*` packages, installed through `onnxruntime-gpu`)
- License: [NVIDIA CUDA Toolkit EULA](https://docs.nvidia.com/cuda/eula/index.html)
  and the [NVIDIA cuDNN license](https://docs.nvidia.com/deeplearning/cudnn/latest/reference/eula.html),
  together with any separate terms accompanying the installed components.
- GPU-accelerated inference requires a compatible NVIDIA GPU, which users must
  obtain separately.
- Commercial use is permitted within the scope of the applicable NVIDIA
  license agreements. Purchasing an NVIDIA GPU does not replace these terms.
- NeuroStun does not contain, redistribute or sublicense NVIDIA proprietary
  software. Users obtain and install these dependencies separately under
  their respective license terms.
- **Critical applications:** The published CUDA and cuDNN SDK agreements state
  that the SDKs as delivered have not been tested or certified by NVIDIA for
  applications where system use or failure could endanger human life or cause
  catastrophic damage. These agreements allocate responsibility to the user
  and contain limitations of liability and indemnification obligations for
  critical applications (CUDA EULA Section 1.2, items 6–7; cuDNN Sections 2.6–2.7).
- As NeuroStun controls a physical industrial robot, users and system integrators
  must verify the license terms accompanying their specific installed NVIDIA
  packages, including any additional restrictions or separate agreements, and
  comply with applicable industrial safety and regulatory requirements.
- The Apache-2.0 license of NeuroStun does not grant additional rights
  to NVIDIA proprietary software.

**FANUC robot controller** (only needed to operate a physical robot)
- The [FANUC ROS 2 driver](https://github.com/FANUC-CORPORATION/fanuc_driver)
  and [FANUC descriptions](https://github.com/FANUC-CORPORATION/fanuc_description)
  used by NeuroStun are open source under Apache-2.0 and permit
  commercial use under their respective license terms.
- Users must obtain the required FANUC robot, controller and controller
  software options separately from FANUC or an authorised supplier.
- Operating a real robot requires the FANUC controller software options:
  **J519 Stream Motion and R912 Remote Motion Interface, or S636 External
  Control Package**, purchased for the applicable controller. See the
  [FANUC quick start](https://fanuc-corporation.github.io/fanuc_driver_doc/main/docs/quick_start/quick_start.html)
  for supported controllers and software versions (tested here with V10.10P/26).
- `tools/actual_position.py` and `camera_calibration/scripts/calib_2d_robot_base.py`
  talk to the controller directly over the Remote Motion Interface (R912).
- Commercial operation is subject to the applicable FANUC hardware, firmware
  and controller software license agreements.
- NeuroStun does not contain or redistribute proprietary FANUC controller
  software or firmware.
- The simulation mode (`fanuc_mock_control.launch.py`) needs no FANUC hardware
  and no controller option.
- Apache-2.0 does not replace or grant proprietary FANUC controller software licenses.

### Separately developed dependency: `ids_shm`

`ids_shm` is a shared-memory camera access package developed by
Tönnies AI Solutions GmbH. It is currently installed from a local wheel
(`ids_shm` version `1.0.12`) and is not included in this repository.
It will be published as a separate open-source package, under its own
license.

The Apache-2.0 license of NeuroStun does not grant rights to the unpublished
`ids_shm` package. Until it is publicly available, the current dependency
configuration cannot be installed in full by external users without obtaining
the required package separately through an authorised channel.

### Models

The detector and keypoint models are based on
[RTMDet](https://github.com/open-mmlab/mmdetection/tree/main/configs/rtmdet) and
[RTMPose](https://github.com/open-mmlab/mmpose/tree/main/projects/rtmpose)
(OpenMMLab, Apache-2.0).

NeuroStun contains no OpenMMLab framework code; it runs exported
ONNX files with ONNX Runtime. The trained model weights (`*.onnx`) and
training datasets are **not** included in this repository and are not licensed
through it.

The licenses of model architectures, pretrained checkpoints, trained weights
and training datasets must be considered separately. Users must obtain or
train compatible models and ensure they have the rights required for their
intended use, including commercial use and redistribution where applicable.

Apache-2.0 does not automatically grant rights to external model weights or datasets.

### Telemetry

ONNX Runtime may collect usage telemetry depending on its version,
build configuration and telemetry backend.

NeuroStun's `follow.sh` sets `ORT_DISABLE_TELEMETRY=1` before starting the
application. When running Python scripts directly, set this environment
variable before ONNX Runtime is initialised. The effectiveness of this setting
depends on the installed build and telemetry backend.

See the [ONNX Runtime privacy documentation](https://github.com/microsoft/onnxruntime/blob/main/docs/Privacy.md).
Users with strict privacy, cybersecurity or offline operation requirements
should verify the network behaviour of their installed dependencies.

### Trademarks

FANUC and LR Mate are trademarks of FANUC CORPORATION. IDS and IDS peak are
trademarks of IDS Imaging Development Systems GmbH. NVIDIA, CUDA and cuDNN are
trademarks of NVIDIA Corporation. NeuroStun is an independent project and is not
affiliated with, endorsed or sponsored by any of these companies.

### Safety

NeuroStun is a research prototype and is not supplied as a certified industrial
safety system. It has not been validated as a safety-rated robot controller
or safety-related control system.

NeuroStun is provided "AS IS", without warranties or conditions of any kind,
subject to Sections 7 and 8 of the Apache License 2.0 and applicable mandatory law.

Users, manufacturers, system integrators and operators are responsible for
assessing the suitability of the software for their intended application,
performing the required risk assessment and fulfilling all applicable safety,
legal and regulatory requirements, including those concerning machinery and,
where relevant, animal welfare.

The robot follows the predictions of the detection models. NeuroStun contains
no model weights and no code for labelling or training; users train the models
themselves with labelled images from their own cell and are responsible for
checking their predictions. To the extent permitted by applicable law, no
responsibility is accepted for wrong model predictions or their consequences.

Commercial use is permitted under Apache-2.0, but the software license does
not constitute a safety certification, regulatory approval or declaration of
conformity. All applicable third-party hardware and software license terms
remain in effect.

---

<div align="center">

Developed by **Tönnies AI Solutions GmbH**, Bielefeld

</div>

## Team

NeuroStun is built by the robotics and AI team of Tönnies AI Solutions GmbH:

| | Name | Role | GitHub |
|---|---|---|---|
| <img src="https://github.com/allatif.png?size=48" width="48" alt=""> | Omar Al-Latif | Lead AI Engineer | [@allatif](https://github.com/allatif) |
| <img src="https://github.com/Mobadawieh.png?size=48" width="48" alt=""> | Mohamad Badawieh | AI Engineer | [@Mobadawieh](https://github.com/Mobadawieh) |
| <img src="https://github.com/ahmedhammami2002.png?size=48" width="48" alt=""> | Ahmed Hammami | AI Engineer | [@ahmedhammami2002](https://github.com/ahmedhammami2002) |
| <img src="https://github.com/meriemjabri.png?size=48" width="48" alt=""> | Meriem Ben Jaber | AI Engineer | [@meriemjabri](https://github.com/meriemjabri) |
| <img src="https://github.com/MartinPlankHarnack.png?size=48" width="48" alt=""> | Martin Acevedo | Head of Hardware Engineering | [@MartinPlankHarnack](https://github.com/MartinPlankHarnack) |
| <img src="https://github.com/LBootsmann.png?size=48" width="48" alt=""> | Lars Bootsmann | Robotics Engineer | [@LBootsmann](https://github.com/LBootsmann) |
| <img src="https://github.com/pierre-jose.png?size=48" width="48" alt=""> | Pierre Jose | Head of Software Development | [@pierre-jose](https://github.com/pierre-jose) |
| <img src="docs/media/avatar-placeholder.svg" width="48" alt=""> | Christina Dauwe | Animal Welfare Specialist | |

Questions and contributions: open an issue or write to github@toennies-ai.de.
