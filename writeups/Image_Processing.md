# Visual SLAM: Image Processing Final Project

> Anika Mahesh, Vivian Mak \
> Image Processing, Reconstruction, and Analysis, Fall 2026

## Introduction
In this project, we want to estimate a camera's position and orientation in real time while building a map of an unknown environment from visual inputs. This is solved through an algorithm called **S**imultaneous **L**ocalization **A**nd **M**apping.

SLAM is an algorithm we've encountered throughout new literature and robotics courses. The algorithm "SLAM" is the foundation of robotic navigation and over the past decade, researchers have built upon this by incorporationing novel methods to reduce noise, optimize memory and compute time, and using different sensors. This algorithm is especially important when deploying robots in unseen environments, like search and rescue applications.

We thought, for the final of this class, combining image processing techniques and robotics concepts would be of good learning. In addition, we haven't done a big project in C++ yet. This led us to implement a version of SLAM, called visual-SLAM, which prioritizes using images as oppsoed to LiDAR to create a richer representation of the world.


## Literature Review (Anika)
> Things to include: papers or other research you found and what you learned from them, also where did you see gaps in the work that has already been done and where your work would be relevant and fill those gaps. 

TODO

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

### Short Term Visual Data (Anika)
---

### Feature Extraction
TODO

### Feature Matching
TODO

### Camera Pose Extraction
TODO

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


### 3D World Representation (Anika)
---
TODO

### Additional Next Steps

**Incoportating the IMU**

Originally, our plan was to incorporate the device's internal IMU into the calculated rotation between frames, but we decided to just focus on utilizing the visual data first. After some [benchmarking](#testing) of the perspective and point algorithm, we saw lots of drift in the rotation and translation estimations. We already have the code for extracting rotation from the IMU, but have not integrated that yet. So our next step would be to design a kalman filter to stabalize the drift by combining the PnP and IMU estimated rotation.

**Pose Clustering** (Anika TODO)
- pose setpoints / additional branching or clusterning of poses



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

## Conclusion (Anika)
>What you learned, what would you have done differently, and any future work or future ideas. Are there any ethical implications of your work? Or can this work potentially be used in a way that does not align with your ethics or values?

TODO

## References (Anika)
TODO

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

