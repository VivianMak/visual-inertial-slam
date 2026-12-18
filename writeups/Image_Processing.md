# Visual SLAM: Image Processing Final Project

> Anika Mahesh, Vivian Mak \
> Image Processing, Reconstruction, and Analysis, Fall 2026

## Introduction
In this project, we want to estimate a camera's position and orientation in real time while building a map of an unknown environment from visual inputs. This is solved through an algorithm called **S**imultaneous **L**ocalization **A**nd **M**apping.

SLAM is an algorithm we've encountered throughout new literature and robotics courses. The algorithm "SLAM" is the foundation of robotic navigation and over the past decade, researchers have built upon this by incorporationing novel methods to reduce noise, optimize memory and compute time, and using different sensors. This algorithm is especially important when deploying robots in unseen environments, like search and rescue applications.

We thought, for the final of this class, combining image processing techniques and robotics concepts would be of good learning. In addition, we haven't done a big project in C++ yet. This led us to implement a version of SLAM, called visual-SLAM, which prioritizes using images as oppsoed to LiDAR to create a richer representation of the world.


## Literature Review
### SLAM
SLAM (Simultaneous Localization and Mapping) has been used for various tasks, including autonomous driving, augmented reality, robotics, and unmanned aerial vehicles. It is well suited for unknown and challenging environments where there isn’t a ground truth of what the map would be, for example, an unknown environment such as a forest or a cave. There are different types of SLAM, such as visual SLAM, which is done through information from cameras, and light detection and ranging (LIDAR) SLAM. LIDAR SLAM needs a specialized lidar sensor to operate; however, visual SLAM uses just cameras. Visual SLAM can be divided into monocular SLAM, stereo SLAM, and RGBD SLAM, depending on the camera type. RGBD SLAM requires depth data in addition to color data, while stereo SLAM requires two calibrated cameras. Monocular SLAM just requires one camera. [1]
### RGBD SLAM
For this project, we used an OAK-D camera [2], which is a stereo camera that includes an IMU. For this project, we decided to work on RGBD SLAM, which uses the RGB color information from the camera and the depth map computed from the two calibrated cameras to map the environment and localize itself. RGBD SLAM allows for easy point-cloud estimation, as a point cloud can be created from just one frame. However, the depth it can measure is limited, as it cannot accurately estimate faraway depths or very close depths. Additionally, storing these point clouds is very compute-intensive. In this project we work on solving these problems and having it run in realtime. We also aim to do this without using any learning algorithms. Many slam approaches use learning algorithms to compute better features [3] or do loop closure [4], however in order to implement ours without any need for training we decided to use algorithms that do not require training for this project.  

## Problem Statement

This is not a novel algorithm, but to practice building a complex algorithm, we wanted to do this from scratch (not using exisiting SLAM libraries).

The goal of this project is to: **_Build a real-time visual-SLAM, from scratch in C++, on the Luxonix OAK-D stereo cameras. The system builds a map of the environment in realtime and localizes itself as the camera moves._**



## Implementation (BOTH)
>Things to include: algorithms you used - please also add descriptions of algorithms you may have used but did not work. I would like to see various things you tried, whether they worked or not, even if you had to pivot in your implementation methods. Please include any mathematical analysis relevant to your implementation. 

### Diagram Overview

We are using the [Luxonis OAK-D Wide](https://shop.luxonis.com/products/oak-d-w) stereo camera to collect visual data. The camera outputs an RGB image, corresponding depth map, and its camera instrinsic matrix. The data getes fed into a `Short-term visual data` node that executes per frame, running feature extraction, matching, and camera pose derivation. The frame represented as a point cloud is then send to the 3D map which continuously populates. The frame is also stored in the `Long-term visual data` node that checks for a loop closure, then performs point cloud and pose optimization to account for drift accumulated througout the recording. Finally, with the corrected map, the camera can confidently determine its location in the map, within the context of the world.


<a id="fig-architecture"></a>
![System architecture of the visual-SLAM pipeline](../media/SystemArchitecture.png)

*Figure 1 – Architecture of our visual-SLAM system.*

### Short Term Visual Data
---

### Feature Extraction
Visual features on the current and previous image are detected using Oriented FAST and Rotated BRIEF (ORB) features. ORB is a computationally efficient feature detection algorithm. ORB is based on FAST which is a algorithm that detects corners efficiently by using pixel intensities around target pixels. Additionally it computes a binary descriptor for each keypoints using intensity comparisons between nearby pixels. It also estimates keypoint orientation to make the descriptors robust to image rotation. 

### Feature Matching
The ORB feature descriptors are then matched based on similarity in previous image and current image. For feature matching brute force matching is used. Brute force matching of features compares the hamming distance between every two descriptors and finds the best matches between them.  

### Camera Pose Extraction
Perspective-n-Point (PnP) with RANSAC is used to estimate the relative camera transformation between two images using  the matched ORB features. For features with valid depth measurements in the reference image, the corresponding 3D coordinates are calculated by using the camera intrinsic matrix. This establishes a set of 3D-to-2D matches between points in the reference camera's coordinate system and their pixel locations in the current image.
PnP estimates the rotation and translation that minimize the error between the previous image 3D points and their the 2D image coordinates of the current image. RANSAC improves the robustness of this estimation by repeatedly sampling subsets of matches, estimating candidate transformations, and evaluating them against the remaining matches to identify and reject outliers caused by incorrect feature matches.
The resulting transformation is represented as a \(4\times4\) transformation matrix. By applying all the transformations to the original position, the camera's pose can be estimated relative to its initial position. This pose is then used to transform locally generated RGB-D point clouds into a common global coordinate system, which allows pointclouds from multiple frames to be merged into a global point cloud.

### Long Term Visual Data
---

### Loop Closure

Loop closure checks for the camera returning to a position it has already seen. The detector first does this geometrically by comparing each new pose against the saved pose history, and a loop is flagged when the camera's world-frame position (x, y, z) comes within `CLOSURE_DIST_THRESH` of an earlier pose. The orientation of each frame is accounted for by the amount of matched features. We decided to take this approach because we will have to backtrace through images for global optimiazation anyways.

To keep this search fast as the history grows, past ℝ³ poses are stored in a KD-tree (nanoflann), so finding the nearest earlier pose takes logarithmic time instead of a scan over every pose.

The main challenge is that the camera is always close to where it just was, so its most recent poses would trigger a false loop closure on nearly every frame. We prevent this with several configurable parameters:

- `DISTANCE_DELAY` to prevent checking for a loop closure until a new frame is some distance away from the previous frame
- `IGNORE_HISTORY` that prevents the pose adding to the search tree until it is some frames away
- `CLOSURE_DIST_THRESH` that is tuneable to set the minimum distance between poses to detect a loop closure
- `CLOSURE_FEATURE_THRES` that is tunable to set the minimum matched features between poses to detect a loop closure. This additional steps accounts for the orientation of the pose by checking the images directly.

Once a loop is detected, the slam pipeline stops collecting additional data and begins optimization.

### Global Map Optimization
We have not implemented global map optimization to correct accumulated pose drift. In the future, we plan to implement global map optimization using GraphSLAM. The nodes of the graph would correspond to camera poses associated with keyframes stored in the KD-tree, while the edges would represent relative transformations between poses. Intermediate poses would be calculated relative to their preceding keyframes. When a loop closure is detected and geometrically verified, global pose graph optimization would be performed using the Gauss–Newton algorithm. The optimized poses would then be used to update the graph, KD-tree, and global point cloud accordingly. 


### 3D World Representation
---
 
In order to maintain realtime performance and reduce the noise in pointclouds, some points are ommitted. These are points with invalid depth because the objects were either too far away or too close. Points that were too close to other points in the pointcloud were also ommitted. Additionally 1 pointcloud was made for every 2 valid frames. Both frames would be compared to find points that were shared in both. These points would then be averaged and displayed. This was to reduce noise. 
Point clouds are be visualized using cloudpeek which is a lightweight external library for visualizing pointclouds in realtime. 

## Results

In the end, we got all parts of the pipeline working together! We were able to create a visualization of the world in real-time and determine the camera's position in the world. This project yield results we are proud of. There weren't necessarily negative results except having more time for additional testing and other methods of SLAM.

### Demo Video
Video Link: https://youtu.be/LpiO9kqMhGA

### Testing
Below, two figures of the measured rotational and translational drift are shown. For more in depth documentation on experiments conducted, see [`docs/Benchmarking.md`](../docs/Benchmarking.md).

<a id="fig-yaw-heatmap"></a>
<img src="../media/benchmark/pnp_yaw_heatmap.png" alt="PnP yaw drift heatmap" width="500">

*Figure 2 – Median PnP yaw drift (degrees) for turns of 30°–180°, measured at the start, at the target angle, and after returning to 0°.*

<br> 

<a id="fig-translation"></a>
<p align="center">
  <img src="../media/benchmark/pnp_translation_x.png" alt="PnP translation along x" width="32%">
  <img src="../media/benchmark/pnp_translation_y.png" alt="PnP translation along y" width="32%">
  <img src="../media/benchmark/pnp_translation_z.png" alt="PnP translation along z" width="32%">
</p>

*Figure 3 – Measured PnP translation for single-axis moves along x (left), y (middle), and z (right). Red markers show the expected position at each 50 mm step; the other two axes should stay at 0.*

## Conclusion
Through this project we learned about SLAM and also about how image processing concepts like feature detection and matching could be applied to robotics to help a robot navigate through a unknown environment. We also created a working realtime SLAM system that mapped the environment over time. However, I think one thing we could have done differently is doing some more research beforehand about the implementation of different exhisting SLAM pipelines as this may have led to us creating a more robust and efficient SLAM system. 

### Additional Next Steps

**Incoportating the IMU**

Originally, our plan was to incorporate the device's internal IMU into the calculated rotation between frames, but we decided to just focus on utilizing the visual data first. After some [benchmarking](#testing) of the perspective and point algorithm, we saw lots of drift in the rotation and translation estimations. We already have the code for extracting rotation from the IMU, but have not integrated that yet. So our next step would be to design a kalman filter to stabalize the drift by combining the PnP and IMU estimated rotation.

**Pose Clustering** 
Transformation matrix estimation is done using 2 images: The most current image and the previous image. However, this can accumelate drift fast as any error in one transformation matrix is propogated to the next one and a small error for every frame can add up to a large error after 100 frames. One way to handle this is to use a Keyframe based approach. Every image is compared against the image attached to the last keyframe. When the camera moves far enough from the previous position that there are few shared features, a new keyframe is added and every subsequent frame is compared to the new pose. This would accumelate drift much slower because drift because the number of poses is a much smaller number than the number of frames which mean small errors accumelate slower. 

## References
[1] Yan, Y.; Li, J.; Liu, Q.; Lv, S.; Wu, Q. RGB-D SLAM: A Review of Methods and Performance Trade-Offs for Different Requirements. Sensors 2026, 26, 3513. https://doi.org/10.3390/s26113513

[2] Luxonis, “OAK-D W: Wide FOV, stereo depth camera.” Accessed: Dec. 14, 2026. [Online]. Available: https://shop.luxonis.com/products/oak-d-w

[3] Mollica, G., Legittimo, M., Dionigi, A., Costante, G., & Valigi, P. (2023). Integrating Sparse Learning-Based Feature Detectors into Simultaneous Localization and Mapping—A Benchmark Study. Sensors, 23(4), 2286. https://doi.org/10.3390/s23042286

[4] Kuse, Manohar, and Shaojie Shen. “Learning Whole-Image Descriptors for Real-Time Loop Detection and Kidnap Recovery under Large Viewpoint Difference.” Robotics and Autonomous Systems, vol. 143, 2021, article 103813, https://doi.org/10.1016/j.robot.2021.103813.

## List of Figures

- [Figure 1 – Architecture of our visual-SLAM system](#fig-architecture)
- [Figure 2 – Median PnP yaw drift for turns of 30°–180°](#fig-yaw-heatmap)
- [Figure 3 – Measured PnP translation along x, y, and z](#fig-translation)

## Ethical Implications

#### 1. Physical Embodiment of SLAM 

The main ethical implication with privacy arises downstream once the algorithm is deployed on physical robots. On its own, SLAM raises data privacy concerns (see below) but the usage of the data could result in significant ramifications. Robots, adopted and novel research, rely on SLAM to map an environment and localize themselves within. For example, the household Roomba builds and stores the floor plan of the owner's home to plan cleaning routes. The map itself holds information of the size, layout, contents, and people. When expanded to a larger scale, SLAM becomes a tool to extract valuable datasets that can be used maliciously and without regulation.

To address this, we will include a responsible usage statement on the repository's main page.

#### 2. Consequences of Errors and Vulnerability

Everything created has flaws and when one forms the foundation of many layers, transparency of potential errors and vulnerability is a priority. SLAM builds a map of the world in which robots rely on to act in the physical world. Even the smallest bias can start a trickle-down effect of losing control of the data, especially in visual data, where information integrity can be lost in context. One example in our algorithm is with the matched features triggering a loop closure. A false match could create a faulty map and every decision built on that map becomes unreliable. Because each processing layer compounds the errors of the one below it, when these vulnerabilities go unchecked, there is a lack of accountability. This begs the question of who is accountable.

To address this, we will be clear in documenting what this project *can* and *can't* do. We will be transparent about its limitations and gaps when brainstorming next steps. We will also make sure to continuously test our code.


#### 3. Data Privacy
SLAM can be used to map different areas. This mapping can be performed using a small camera mounted on robots that may become a regular part of people's lives. However, the data captured for SLAM can contain personally identifiable information, such as faces, ID cards, and license plates, which should not be stored without appropriate privacy safeguards. These maps are usually stored for later use by the robots and are sometimes displayed. Potential solutions include avoiding the storage of sensitive data or implementing algorithms that blur or remove identifying information from point clouds and images.

To address this concern, we are filming in locations with few people and primarily capturing the environment. Since we are working in a controlled environment, we can minimize the collection of personally identifiable information and review our data before publishing it on our websites or GitHub.

#### 4. Implementation
We aim to document the project well, documenting how the code works, the tests run and also writing readable code which helps people attempting to read and understand the code. In addition to this we try and make it easy to run and reproduce. This enables us to be more transparent on what we did so others can reproduce the code easily. Many things are published as flashy demos that hide the cracks behind the demo. But by documenting our code well and making the program easy to run and test we are more honest to people interested in this about what the program is good at and what it is not good at. 



Relevant Articles
- https://arxiv.org/html/2405.01398v1
- https://plato.stanford.edu/entries/ethics-ai/#ScoEthAIRob
- https://digitalcommons.calpoly.edu/cgi/viewcontent.cgi?article=1020&context=phil_fac 
- https://link.springer.com/article/10.1007/s10586-026-06202-w


## Responsible Usage Statement

This is a student project and a **work in progress**. It is a learning prototype, not a finished or validated SLAM system. See the [Ethical Implications](writeups/Image_Processing.md#ethical-implications) section of our writeup for more discussion.

#### What it can and can't do
- Camera motion is estimated frame to frame with PnP, so the rotational and translational components' errors compound. See [benchmarking](docs/Benchmarking.md).
- Loop closures are detected but not used to correct the map. Global map optimization is not implemented yet.
- Points that fall outside of the Luxonis camera's depth range have invalid depth and are dropped.
- We have only tested one OAK-D Wide camera in small, controlled indoor spaces. 

#### Intended use

Education, research, and experimentation. Do not use this to guide robots in any safety-critical setting, and do not present its maps or poses as ground truth. A wrong position or map could cause harm, and needs to be checked independently.

#### Privacy and consent

SLAM maps can reveal a space's layout, contents, and the people in it, and camera frames can capture faces, ID cards, and license plates. Only map spaces you own or have permission to record, avoid capturing people, and do not use this to map or monitor others without their knowledge. Review and remove sensitive data before sharing it.

