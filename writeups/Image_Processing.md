# Image Processing Final: viSLAM

Outline Document: https://docs.google.com/document/d/1Hz7tyRU8zlKcluSYOT_VcN5xi2gQ5nNrNfyRg7kLd4U/edit?tab=t.0

## Introduction (Vivian)
> Things to include: brief description of your overall project, why you chose this project, anything else you think is relevant. 


## Literature Review (Anika)
Things to include: papers or other research you found and what you learned from them, also where did you see gaps in the work that has already been done and where your work would be relevant and fill those gaps. 

## Problem Statement (Vivian)
Things to include: having chosen a broad project idea and done a literature review, what was your goal for this specific project?

## Implementation (BOTH)
Things to include: algorithms you used - please also add descriptions of algorithms you may have used but did not work. I would like to see various things you tried, whether they worked or not, even if you had to pivot in your implementation methods. Please include any mathematical analysis relevant to your implementation. 

### Diagram Overview
![alt text](../media/SystemArchitecture.png)
Figure 1 - Shows the architecture of our RGBD SLAM system. 

### Short Term Visual Data (Anika)

#### Feature Extraction

#### Feature Matching


#### Camera Pose Extraction




### Long Term Visual Data (Vivian)

#### Loop Closure

#### Global Map Optimization


## Results (Vivian)
Things to include: both negative and positive results, images, formulations, etc. 

### Demo Video


### Testing

## Conclusion (Anika)
What you learned, what would you have done differently, and any future work or future ideas. Are there any ethical implications of your work? Or can this work potentially be used in a way that does not align with your ethics or values?

## References (Anika)

## List of Figures (Vivian)





## Ethical Implications

Canvas Assignment: https://canvas.olin.edu/courses/1067/assignments/20927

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
