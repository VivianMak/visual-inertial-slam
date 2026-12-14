# Visual Interial SLAM

> Anika Mahesh, Vivian Mak \
> Image Processing, Data Structure and Algorithm Course

## Goal
Building visual-inertial SLAM, using the OAK-D stereo cameras and built-in IMU to track the camera’s position and orientation as it moves while building a map of its surroundings.



## Resources

### External Libraries Used

- [DepthAI](https://github.com/luxonis/depthai-core/tree/main)
- [Nanoflann](https://github.com/jlblancoc/nanoflann/tree/master)
- [Cloudpeak](https://github.com/Geekgineer/CloudPeek)
- [Opencv](https://github.com/opencv/opencv)

### Literature Review
SLAM has been used for various tasks including autonomous driving,  augmented reality, robotics, unmanned areial vehicles. It is well suited for unknown and challenging environments where there isnt a ground truth of what the map would be. For example a unknown environment such as a forest or a cave. There are different types of SLAM such as visual slam which is done though information from cameras, light detection and ranging(LIDAR) Slam. LIDAR Slam needs a specialized lidar sensor to operate however visual slam uses just cameras. Visual slam can be divided into monocular slam, stereo SLAM, RGBD SLAM depending on the camera type. RGBD slam requires depth data in addition to color data while stereo slam requires 2 calibrated cameras. Monocular SLAM just requires one camera. 
For this project we used a OAK-D camera which is a stereo camera which includes a IMU. However for this project we decided to work on RGBD slam which uses the RGB color information from the camera and the depth map computed from the 2 calibrated cameras to map the environment and localize itself. As part of this project we also conducted a literature review of the various approaches of performing RGBD SLAM.  

## System Architecture


## AI Acknowledgement

- Ideas for testing the nodes and system architecture were brainstormed by us, some implementation done generatively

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

