// Test plotPoses: plot a random walk of poses with random orientations.
#include "plot/plot.hpp"

#include <deque>
#include <random>

/**
 * ALL PLOTTING CODE WAS MADE GENRATIVELY.
 */

int main()
{
    std::mt19937 rng(std::random_device{}());
    std::normal_distribution<double> step(0.0, 0.3);

    std::deque<Pose> poses;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    for (int i = 0; i < 5; ++i) {
        Pose p;
        p.time = i * 0.1;
        p.t = position;
        p.q = Eigen::Quaterniond::UnitRandom();
        poses.push_back(p);

        position += Eigen::Vector3d(step(rng), step(rng), step(rng));
    }
    plotPoses(poses, "Random poses");
}
