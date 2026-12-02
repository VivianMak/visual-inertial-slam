# Image Processing Final: viSLAM

Outline Document: https://docs.google.com/document/d/1Hz7tyRU8zlKcluSYOT_VcN5xi2gQ5nNrNfyRg7kLd4U/edit?tab=t.0

## Introduction

## Literature Review

## Problem Statement


## Implementation


## Results

## Conclusion

## References

## List of Figures


## Ethical Implications

Canvas Assignment: https://canvas.olin.edu/courses/1067/assignments/20927

#### 1. Physical Embodiment of SLAM 

The main ethical implciation with privacy arises downstream once the algorithm is deployed on physical robots. On its own, SLAM raises data privacy concerns (see blow) but the usage? of the data could result in significant ramifications. Robots, adopted and novel research, rely on SLAM to map an environment and localize themselves within. For example, the household Roomba builds and stores the floor plan of the owner's home to plan clearning routes. The map itself holds information of the size, layout, contents, and people. When expanded to a larger scale, SLAM becomes a tool to extract valuable datasets that can be used maliciously and without regulation.

To address this, we will include a responsible usage statement on the repository's main page.

#### 2. Consequences of Errors and Vulnerability

Everything created has flaws and when one forms the foundation of many layers, transparency of potential errors and vulnerability is a priority. SLAM builds a map of the world in which robots rely on to act in the physical world. Even the smallest bias can start a trickle-down effect of losing control of the data, especially in visual data, where information integrity can be lost in context. One example in our algorithm is with the matched features triggering a loop closure. A false match could create a faulty map and evyer decision built on that map becomes unrealiable. Because each processing layer compounds the errors of the one below it, when these vulnerabilities go uncheck, there is a lack of accountability. This begs the question of who is accountable.

To address this, we will be clear in documenting what this project *can* and *can't* do. We will be transparent about its limitations and gaps when brainstorming next steps. We will also make sure to continuously test our code.


#### 3. Data Privacy (SHOULD PROB DO THIS ONE)

#### 4.


Relevant Articles
- https://arxiv.org/html/2405.01398v1
- https://plato.stanford.edu/entries/ethics-ai/#ScoEthAIRob
- https://digitalcommons.calpoly.edu/cgi/viewcontent.cgi?article=1020&context=phil_fac 