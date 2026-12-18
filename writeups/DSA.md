# Visual SLAM: Data Structures and Algorithm Final Project

> Anika Mahesh, Vivian Mak \
> Data Structures and Algorithm, Fall 2026


## Introduction
In this project, we want to estimate a camera's position and orientation in real time while building a map of an unknown environment from visual inputs. This is solved through an algorithm called **S**imultaneous **L**ocalization **A**nd **M**apping.

SLAM is an algorithm we've encountered throughout new literature and robotics courses. The algorithm "SLAM" is the foundation of robotic navigation and over the past decade, researchers have built upon this by incorporationing novel methods to reduce noise, optimize memory and compute time, and using different sensors. This algorithm is especially important when deploying robots in unseen environments, like search and rescue applications.

We wanted to do a project where the choice of data structures is critical when handling large amounts of information. We also hadn't built a large project in C++ yet. This project is also part of Image Processing which led us to visual SLAM. The algorithm uses camera images to build a map while tracking the camera's position in it. Every frame adds a dense point cloud and a new pose that must be stored and searched again on the next frame to stay real time, so we used a KD-tree for nearby-pose lookup, a spatial hash grid to merge overlapping points, and a deque for the pose history.

The goal of this project is to: **_Build a real-time visual-SLAM, from scratch in C++, on the Luxonix OAK-D stereo cameras. The system builds a map of the environment in realtime and localizes itself as the camera moves._**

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


### Running SLAM
---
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
### Or watch the DEMO:
Video Link: https://youtu.be/LpiO9kqMhGA

<br>

## Background and Literature Review
### SLAM
SLAM (Simultaneous Localization and Mapping) has been used for various tasks, including autonomous driving, augmented reality, robotics, and unmanned aerial vehicles. It is well suited for unknown and challenging environments where there isn’t a ground truth of what the map would be, for example, an unknown environment such as a forest or a cave. There are different types of SLAM, such as visual SLAM, which is done through information from cameras, and light detection and ranging (LIDAR) SLAM. LIDAR SLAM needs a specialized lidar sensor to operate; however, visual SLAM uses just cameras. Visual SLAM can be divided into monocular SLAM, stereo SLAM, and RGBD SLAM, depending on the camera type. RGBD SLAM requires depth data in addition to color data, while stereo SLAM requires two calibrated cameras. Monocular SLAM just requires one camera. [1]
### RGBD SLAM
For this project, we used an OAK-D camera [2], which is a stereo camera that includes an IMU. For this project, we decided to work on RGBD SLAM, which uses the RGB color information from the camera and the depth map computed from the two calibrated cameras to map the environment and localize itself. RGBD SLAM allows for easy point-cloud estimation, as a point cloud can be created from just one frame. However, the depth it can measure is limited, as it cannot accurately estimate faraway depths or very close depths. Additionally, storing these point clouds is very compute-intensive. In this project we work on solving these problems and having it run in realtime. We also aim to do this without using any learning algorithms. Many slam approaches use learning algorithms to compute better features [3] or do loop closure [4], however in order to implement ours without any need for training we decided to use algorithms that do not require training for this project.  

### Citations
[1] Yan, Y.; Li, J.; Liu, Q.; Lv, S.; Wu, Q. RGB-D SLAM: A Review of Methods and Performance Trade-Offs for Different Requirements. Sensors 2026, 26, 3513. https://doi.org/10.3390/s26113513

[2] Luxonis, “OAK-D W: Wide FOV, stereo depth camera.” Accessed: Dec. 14, 2026. [Online]. Available: https://shop.luxonis.com/products/oak-d-w

[3] Mollica, G., Legittimo, M., Dionigi, A., Costante, G., & Valigi, P. (2023). Integrating Sparse Learning-Based Feature Detectors into Simultaneous Localization and Mapping—A Benchmark Study. Sensors, 23(4), 2286. https://doi.org/10.3390/s23042286

[4] Kuse, Manohar, and Shaojie Shen. “Learning Whole-Image Descriptors for Real-Time Loop Detection and Kidnap Recovery under Large Viewpoint Difference.” Robotics and Autonomous Systems, vol. 143, 2021, article 103813, https://doi.org/10.1016/j.robot.2021.103813.
## System Architecture

### Diagram Overview

As shown in [Figure 1](#fig-architecture), our system uses a [Luxonis OAK-D Wide](https://shop.luxonis.com/products/oak-d-w) stereo camera, which outputs an RGB image, a corresponding depth map, and its camera intrinsic matrix. Processing is divided into three components: short-term visual data processing, long-term visual data processing, and data visualization. The short-term visual data node runs on every incoming frame. It extracts and matches features, then uses them to derive how the camera moved relative to the previous frame. This transformation is applied to a point cloud generated from the RGB frame and its depth map, which is added to a 3D map that is displayed in real time. Displaying every point would sacrifice real-time performance because of the volume of data, so only points that do not overlap with existing points are stored. The long-term visual data node also runs on every frame and checks for potential loop closures by determining whether the current pose is sufficiently close to a previous pose in history. Our system currently detects loop closures, but we do not yet implement global map optimization to correct the accumulated pose drift.

<a id="fig-architecture"></a>
![System architecture of the visual-SLAM pipeline](../media/SystemArchitecture.png)
*Figure 1 – Architecture of our visual-SLAM system.*

### Short Term Visual Data (Anika)
---

#### Camera Pose Extraction from Features
Visual features on the current and previous image are detected using ORB. These features are then matched based on similarity in previous image and current image. For feature matching brute force matching is used. PnP RANSAC on the features with valid depths is used to determine the camera transformation that happened between both images using all the features. This transformation matrix can be accumelated over time to estimate the camera pose and merge RGBD data into a  global point cloud

### Long Term Visual Data
---

#### Loop Closure
Loop closure checks for the camera returning to a position it has already seen. The detector first does this geometrically by comparing each new pose against the saved pose history, and a loop is flagged when the camera's world-frame position (x, y, z) comes within `CLOSURE_DIST_THRESH` of an earlier pose. The orientation of each frame is accounted for by the amount of matched features. We decided to take this approach because we will have to backtrace through images for global optimiazation anyways.

To keep this search fast as the history grows, past ℝ³ poses are stored in a KD-tree (nanoflann), so finding the nearest earlier pose takes logarithmic time instead of a scan over every pose.

The main challenge is that the camera is always close to where it just was, so its most recent poses would trigger a false loop closure on nearly every frame. We prevent this with several configurable parameters:

- `DISTANCE_DELAY` to prevent checking for a loop closure until a new frame is some distance away from the previous frame
- `IGNORE_HISTORY` that prevents the pose adding to the search tree until it is some frames away
- `CLOSURE_DIST_THRESH` that is tuneable to set the minimum distance between poses to detect a loop closure
- `CLOSURE_FEATURE_THRES` that is tunable to set the minimum matched features between poses to detect a loop closure. This additional steps accounts for the orientation of the pose by checking the images directly.

Once a loop is detected, the slam pipeline stops collecting additional data and begins optimization.

#### Global Map Optimization
We have not implemented global map optimization to correct accumulated pose drift. In the future, we plan to implement global map optimization using GraphSLAM. The nodes of the graph would correspond to camera poses associated with keyframes stored in the KD-tree, while the edges would represent relative transformations between poses. Intermediate poses would be calculated relative to their preceding keyframes. When a loop closure is detected and geometrically verified, global pose graph optimization would be performed using the Gauss–Newton algorithm. The optimized poses would then be used to update the graph, KD-tree, and global point cloud accordingly. 



### 3d Map Generation and Visualization
---
 
In order to maintain realtime performance and reduce the noise in pointclouds, some points are ommitted. These are points with invalid depth because the objects were either too far away or too close. Points that were too close to other points in the pointcloud were also ommitted. Additionally 1 pointcloud was made for every 2 valid frames. Both frames would be compared to find points that were shared in both. These points would then be averaged and displayed. This was to reduce noise. 
Point clouds are be visualized using cloudpeek which is a lightweight external library for visualizing pointclouds in realtime. 





## Benchmarking PnP

Below, two figures of the measured rotational and translational drift are shown. For more in depth documentation on experiments conducted, see [`docs/Benchmarking.md`](../docs/Benchmarking.md).

### PnP Rotation Around Yaw
<a id="fig-yaw-heatmap"></a>
<img src="../media/benchmark/pnp_yaw_heatmap.png" alt="PnP yaw drift heatmap" width="500">

*Figure 2 – Median PnP yaw drift (degrees) for turns of 30°–180°, measured at the start, at the target angle, and after returning to 0°.*

### PnP Translation Along X, Y, Z

<a id="fig-translation"></a>
<p align="center">
  <img src="../media/benchmark/pnp_translation_x.png" alt="PnP translation along x" width="32%">
  <img src="../media/benchmark/pnp_translation_y.png" alt="PnP translation along y" width="32%">
  <img src="../media/benchmark/pnp_translation_z.png" alt="PnP translation along z" width="32%">
</p>

*Figure 3 – Measured PnP translation for single-axis moves along x (left), y (middle), and z (right). Red markers show the expected position at each 50 mm step; the other two axes should stay at 0.*


## Next Steps

- Use a learned approach for loop closure, reduce compute time
- Try and map a larger area on the school
- Improve processing higher FPS for denser data
- Perform global correction after loop closure
- Incorporate IMU data (sensor fusion)
- Noise reduction

## AI Acknowledgement

- Initial device setup debugging 
- Ideas for test conducted were brainstormed individually then implemented generatively
- Benchmarking python plotting scripts
- Helper functions for pretty print, saving data to csv, and loading data from csv
