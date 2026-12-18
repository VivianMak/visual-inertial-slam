# Visual SLAM

> Anika Mahesh, Vivian Mak

**_Building a real-time visual-SLAM, from scratch in C++, on the Luxonix OAK-D stereo cameras. The system builds a map of the environment in realtime and localizes itself as the camera moves._**

## Setup

1. **Install [DepthAI](https://github.com/luxonis/depthai-core/tree/main) (C++).** It interfaces with the camera and calculates depth from the stereo cameras. See
   [Installing the DepthAI API](docs/setup.md#installing-the-depthai-api). We use `depthai-core==v3.12.1`.
2. **Camera permissions (Linux).** If you see `X_LINK_UNBOOTED` errors, see
   [Connecting to the Camera](docs/setup.md#connecting-to-the-camera).
3. **Other dependencies:**
   - [Eigen3](https://eigen.tuxfamily.org/) - linear algebra for poses and transformations
   - [OpenCV](https://github.com/opencv/opencv) - PnP RANSAC, feature detection and matching
   - GLEW, GLFW, OpenGL, TBB - required by CloudPeek for rendering and parallel processing
   - [Nanoflann](https://github.com/jlblancoc/nanoflann/tree/master) - KD-tree for loop closure *(header-only, already in `include/external_lib/`)*
   - [CloudPeek](https://github.com/Geekgineer/CloudPeek) - real-time point cloud visualization *(header-only, already in `include/external_lib/`)*


## Running SLAM
Building the project:
```bash
cd ~/visual-inertial-slam
cmake -S . -B build -D CMAKE_PREFIX_PATH=$HOME/.local/depthai
cmake --build build --target slam -j$(nproc)
```

Running the project:
```
./build/slam
```
### Or watch the demo video:
Video Link: https://youtu.be/LpiO9kqMhGA

## System Architecture
### Diagram Overview
<a id="fig-architecture"></a>
![System architecture of the visual-SLAM pipeline](media/SystemArchitecture.png)
*Figure 1 – Architecture of our visual-SLAM system.*

As shown in [Figure 1](#fig-architecture), our system uses a [Luxonis OAK-D Wide](https://shop.luxonis.com/products/oak-d-w) stereo camera, which outputs an RGB image, a corresponding depth map, and its camera intrinsic matrix. Processing is divided into three components: short-term visual data processing, long-term visual data processing, and data visualization. The short-term visual data node runs on every incoming frame. It extracts and matches features, then uses them to derive how the camera moved relative to the previous frame. This transformation is applied to a point cloud generated from the RGB frame and its depth map, which is added to a 3D map that is displayed in real time. Displaying every point would sacrifice real-time performance because of the volume of data, so only points that do not overlap with existing points are stored. The long-term visual data node also runs on every frame and checks for potential loop closures by determining whether the current pose is sufficiently close to a previous pose in history. Our system currently detects loop closures, but we do not yet implement global map optimization to correct the accumulated pose drift.

**Next Step for global optimization: https://github.com/VivianMak/pose_graph_optimization_for_SLAM**

## Benchmarking PnP Drift

Below, two figures of the measured rotational and translational drift are shown. For more in depth documentation on experiments conducted, see [`docs/Benchmarking.md`](docs/Benchmarking.md).

### PnP Rotation Around Yaw
<a id="fig-yaw-heatmap"></a>
<img src="media/benchmark/pnp_yaw_heatmap.png" alt="PnP yaw drift heatmap" width="500">

*Figure 2 – Median PnP yaw drift (degrees) for turns of 30°–180°, measured at the start, at the target angle, and after returning to 0°.*

### PnP Translation Along X, Y, Z

<a id="fig-translation"></a>
<p align="center">
  <img src="media/benchmark/pnp_translation_x.png" alt="PnP translation along x" width="32%">
  <img src="media/benchmark/pnp_translation_y.png" alt="PnP translation along y" width="32%">
  <img src="media/benchmark/pnp_translation_z.png" alt="PnP translation along z" width="32%">
</p>

*Figure 3 – Measured PnP translation for single-axis moves along x (left), y (middle), and z (right). Red markers show the expected position at each 50 mm step; the other two axes should stay at 0.*

<br>

## Responsible Usage Statement

This is a student project and a **work in progress**. It is a learning prototype, not a finished or validated SLAM system.

#### What it can and can't do
- Camera motion is estimated frame to frame with PnP, so the rotational and translational components' errors compound. See [benchmarking](docs/Benchmarking.md).
- Loop closures are detected but not used to correct the map. Global map optimization is not implemented yet.
- Points that fall outside of the Luxonis camera's depth range have invalid depth and are dropped.
- We have only tested one OAK-D Wide camera in small, controlled indoor spaces. 

#### Intended use

Education, research, and experimentation. Do not use this to guide robots in any safety-critical setting, and do not present its maps or poses as ground truth. A wrong position or map could cause harm, and needs to be checked independently.

#### Privacy and consent

SLAM maps can reveal a space's layout, contents, and the people in it, and camera frames can capture faces, ID cards, and license plates. Only map spaces you own or have permission to record, avoid capturing people, and do not use this to map or monitor others without their knowledge. Review and remove sensitive data before sharing it.

See the [Ethical Implications](writeups/Image_Processing.md#ethical-implications) section of our writeup for more discussion.
