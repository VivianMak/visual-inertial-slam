# Visual Interial SLAM

> Anika Mahesh, Vivian Mak

## Goal
Building visual-inertial SLAM, using the OAK-D stereo cameras and built-in IMU to track the camera’s position and orientation as it moves while building a map of its surroundings. It runs in realtime and maps and localizes as the camera moves. 

## Background and Literature Review
### SLAM
SLAM (Simultaneous Localization and Mapping) has been used for various tasks, including autonomous driving, augmented reality, robotics, and unmanned aerial vehicles. It is well suited for unknown and challenging environments where there isn’t a ground truth of what the map would be, for example, an unknown environment such as a forest or a cave. There are different types of SLAM, such as visual SLAM, which is done through information from cameras, and light detection and ranging (LIDAR) SLAM. LIDAR SLAM needs a specialized lidar sensor to operate; however, visual SLAM uses just cameras. Visual SLAM can be divided into monocular SLAM, stereo SLAM, and RGBD SLAM, depending on the camera type. RGBD SLAM requires depth data in addition to color data, while stereo SLAM requires two calibrated cameras. Monocular SLAM just requires one camera. [1]
### RGBD SLAM
For this project, we used an OAK-D camera [2], which is a stereo camera that includes an IMU. However, for this project, we decided to work on RGBD SLAM, which uses the RGB color information from the camera and the depth map computed from the two calibrated cameras to map the environment and localize itself. RGBD SLAM allows for easy point-cloud estimation, as a point cloud can be created from just one frame. However, the depth it can measure is limited, as it cannot accurately estimate faraway depths or very close depths. Additionally, storing these point clouds is very compute-intensive.

### Citations
[1] Yan, Y.; Li, J.; Liu, Q.; Lv, S.; Wu, Q. RGB-D SLAM: A Review of Methods and Performance Trade-Offs for Different Requirements. Sensors 2026, 26, 3513. https://doi.org/10.3390/s26113513
[2] Luxonis, “OAK-D W: Wide FOV, stereo depth camera.” Accessed: Dec. 14, 2026. [Online]. Available: https://shop.luxonis.com/products/oak-d-w

## System Architecture

### Diagram Overview
![alt text](media/SystemArchitecture.png)
Figure 1 - Shows the architecture of our RGBD SLAM system. 

Our system can be broadly divided into three components: short-term visual data processing, long-term visual data processing, and data visualization. Short-term visual data processing involves processing each incoming image and determining how the camera has moved relative to the previous image. Once this transformation is estimated, it is applied to a point cloud generated from the RGB frame and its corresponding depth map. However, displaying all these points would sacrifice real-time performance due to the large volume of data. To address this, only points that do not overlap with existing points are stored.
Our long-term visual data node runs every frame and checks for potential loop closures by determining whether the current pose is sufficiently close to a previous pose, excluding the 10 most recent poses. 
While our currently detects a loop closure, we do not implement global map optimization using loop closure to correct accumulated pose drift. This remains a direction for future work. 

### Camera Pose Extraction from Features - Short Term Visual Data
Visual features on the current and previous image are detected using ORB. These features are then matched based on similarity in previous image and current image. For feature matching brute force matching is used. PnP RANSAC on the features with valid depths is used to determine the camera transformation that happened between both images using all the features. This transformation matrix can be accumelated over time to estimate the camera pose and merge RGBD data into a  global point cloud


### Loop Closure - Long Term Visual Data

The loop closure checks for a visual match between the current pose and any pose in history. It is calculted based on the euclidean distance of the x,y,z location in the world coordinate frame, but doesn't account for orientation. 
The closure class keeps track and searches through the pose history via a Kd-tree to optimize compute time for a multi-dimension search space. However, a problem arises when the current pose automatically detects a loop closure with its previous frame. To prevent this, there are configurable values such as 

- `DISTANCE_DELAY` to prevent checking for a loop closure until a new frame is some distance away from the previous frame
- `IGNORE_HISTORY` that prevents the pose adding to the search tree until it is some frames away
- `CLOSURE_DIST_THRESH` that is tuneable to set the minimum distance between poses to detect a loop closure
- `CLOSURE_FEATURE_THRES` that is tunable to set the minimum matched features between poses to detect a loop closure. This additional steps accounts for the orientation of the pose by checking the images directly. __This method might be faster than encoding 6 dimensional values in the kd-tree.__

Once a loop is detected, the slam pipeline ends...

We have not implemented global map optimization to correct accumulated pose drift. In the future, we plan to implement global map optimization using GraphSLAM. The nodes of the graph would correspond to camera poses associated with keyframes stored in the KD-tree, while the edges would represent relative transformations between poses. Intermediate poses would be calculated relative to their preceding keyframes. When a loop closure is detected and geometrically verified, global pose graph optimization would be performed using the Gauss–Newton algorithm. The optimized poses would then be used to update the graph, KD-tree, and global point cloud accordingly. 



### 3d Map Generation and Visualization
 
In order to maintain realtime performance and reduce the noise in pointclouds, some points are ommitted. These are points with invalid depth because the objects were either too far away or too close. Points that were too close to other points in the pointcloud were also ommitted. Additionally 1 pointcloud was made for every 2 valid frames. Both frames would be compared to find points that were shared in both. These points would then be averaged and displayed. This was to reduce noise. 
Point clouds are be visualized using cloudpeek which is a lightweight external library for visualizing pointclouds in realtime. 


## Setup

1. **Install DepthAI (C++).** See
   [Installing the DepthAI API](docs/setup.md#installing-the-depthai-api). We use `depthai-core` v3.12.1.
2. **Camera permissions (Linux).** If you see `X_LINK_UNBOOTED` errors, see
   [Connecting to the Camera](docs/setup.md#connecting-to-the-camera).
3. **Other dependencies:** Eigen3, OpenCV, GLEW, GLFW, TBB, OpenGL.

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


### External Libraries Used

- [DepthAI](https://github.com/luxonis/depthai-core/tree/main) - Used for interfacing with the camera and calculating depth from the stereo camera
- [Nanoflann](https://github.com/jlblancoc/nanoflann/tree/master) - For KD trees
- [Cloudpeak](https://github.com/Geekgineer/CloudPeek) - for visualization of the pointclouds
- [OpenCV](https://github.com/opencv/opencv) - for PnPRansac, Feature Detection and Matching


## Benchmarking PnP

For more in depth documentation on experiments conducted, see [`docs/Benchmarking.md`](docs/Benchmarking.md).

## Next Steps

- Use a learned approach for loop closure, reduce compute time
-Try and map a larger area on the school
- Improve frames per second of the algorithm
Short term
- Perform global correction after loop closure
- Incorporate IMU data (sensor fusion)
- Removing noise

## AI Acknowledgement

- Initial device setup debugging 
- Ideas for test conducted were brainstormed individually then implemented generatively
- Benchmarking python plotting scripts
- Helper functions for pretty print, saving data to csv, and loading data from csv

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