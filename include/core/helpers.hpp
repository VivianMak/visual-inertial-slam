#pragma once

#include <iostream>
#include <Eigen/Geometry>

#include "core/types.hpp"

/* Print a formatted matrix. */
inline void printMat(const Pose& mat) {

    // print time
    std::cout << "t = " << mat.time << " s\n";

    // print full 4x4, fixed width so columns line up
    const Eigen::Matrix4d m = mat.toIsometry().matrix();
    for (int r = 0; r < 4; ++r) {
        std::cout << "  [" << m.row(r) << "]\n";
    }
}
