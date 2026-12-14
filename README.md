# Visual Interial SLAM

> Anika Mahesh, Vivian Mak \
> Image Processing, Data Structure and Algorithm Course

## Goal
Building visual-inertial SLAM, using the OAK-D stereo cameras and built-in IMU to track the camera’s position and orientation as it moves while building a map of its surroundings. It runs in realtime and maps and localizes as the camera moves. 

## Background and Literature Review
### SLAM
SLAM has been used for various tasks, including autonomous driving, augmented reality, robotics, and unmanned aerial vehicles. It is well suited for unknown and challenging environments where there isn’t a ground truth of what the map would be, for example, an unknown environment such as a forest or a cave. There are different types of SLAM, such as visual SLAM, which is done through information from cameras, and light detection and ranging (LIDAR) SLAM. LIDAR SLAM needs a specialized lidar sensor to operate; however, visual SLAM uses just cameras. Visual SLAM can be divided into monocular SLAM, stereo SLAM, and RGBD SLAM, depending on the camera type. RGBD SLAM requires depth data in addition to color data, while stereo SLAM requires two calibrated cameras. Monocular SLAM just requires one camera. [1]
### RGBD SLAM
For this project, we used an OAK-D camera [2], which is a stereo camera that includes an IMU. However, for this project, we decided to work on RGBD SLAM, which uses the RGB color information from the camera and the depth map computed from the two calibrated cameras to map the environment and localize itself. RGBD SLAM allows for easy point-cloud estimation, as a point cloud can be created from just one frame. However, the depth it can measure is limited, as it cannot accurately estimate faraway depths or very close depths. Additionally, storing these point clouds is very compute-intensive.

### Citations
[1] Yan, Y.; Li, J.; Liu, Q.; Lv, S.; Wu, Q. RGB-D SLAM: A Review of Methods and Performance Trade-Offs for Different Requirements. Sensors 2026, 26, 3513. https://doi.org/10.3390/s26113513
[2] Luxonis, “OAK-D W: Wide FOV, stereo depth camera.” Accessed: Dec. 14, 2026. [Online]. Available: https://shop.luxonis.com/products/oak-d-w

## System Architecture
![alt text](media/SystemArchitecture.png)
Figure 1 - Shows the architecture of our RGBD SLAM system. 

### Camera Pose Extraction from Features - Short Term Visual Data
ORB feature detection

brute force matching

PnP 

Ransac

Data storage


### Loop Closure - Long Term Visual Data


### 3d Map Generation and Visualization
 
point cloud fusion

point cloud display. 

### External Libraries Used

- [DepthAI](https://github.com/luxonis/depthai-core/tree/main) - Used for interfacing with the camera and calculating depth from the stereocamera.
- [Nanoflann](https://github.com/jlblancoc/nanoflann/tree/master) - For KD trees
- [Cloudpeak](https://github.com/Geekgineer/CloudPeek) - for visualization of the pointclouds
- [OpenCV](https://github.com/opencv/opencv) - for PnPRansac, Feature Detection and Matching


### Run the Slam System

Build the project

```bash
cd ~/visual-inertial-slam

cmake -S . -B build-wsl -DCMAKE_PREFIX_PATH="$HOME/.local"
cmake --build build-wsl --target slam -j2
```

Run the project
```bash
DEPTHAI_BOOTUP_TIMEOUT=30000 ./build/slam
```
### Demo Video
Video Link: https://youtu.be/LpiO9kqMhGA


### Drift Tests 


### Next Steps
Long term
- Use a learned approach for loop closure, reduce compute time
-Try and map a larger area on the school
- Improve frames per second of the algorithm
Short term
- Perform global correction after loop closure
- Incorporate IMU data (sensor fusion)
- Removing noise

## AI Acknowledgement

- Ideas for testing the nodes and system architecture were brainstormed by us, some implementation done generatively