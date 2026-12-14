#pragma once

#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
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

/**
 * @brief Save poses as CSV, one pose per line: time, tx, ty, tz, qw, qx, qy, qz.
 * @param path Output file; missing parent directories are created.
 * @param poses Poses in order, e.g. SLAM's pose_history (translation in mm).
 * @return Whether the whole file was written.
 */
inline bool savePoses(const std::filesystem::path& path, const std::deque<Pose>& poses) {
    std::error_code error;
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path(), error);
    if (error) return false;

    std::ofstream file(path);
    if (!file) return false;

    // full double precision so loadPoses gets back exactly what was saved
    file << std::setprecision(std::numeric_limits<double>::max_digits10);
    file << "# time_s,tx_mm,ty_mm,tz_mm,qw,qx,qy,qz\n";
    for (const Pose& p : poses) {
        file << p.time << ',' << p.t.x() << ',' << p.t.y() << ',' << p.t.z() << ','
             << p.q.w() << ',' << p.q.x() << ',' << p.q.y() << ',' << p.q.z() << '\n';
    }
    return static_cast<bool>(file);
}

/**
 * @brief Load poses saved by savePoses, e.g. to replay a run into the loop closure detector.
 * @throws std::runtime_error If the file can't be opened or a line doesn't have 8 numbers.
 */
inline std::deque<Pose> loadPoses(const std::filesystem::path& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Could not open pose file: " + path.string());

    std::deque<Pose> poses;
    std::string line;
    for (std::size_t line_number = 1; std::getline(file, line); ++line_number) {
        if (line.empty() || line[0] == '#') continue;

        // commas -> spaces so the numbers can be streamed out
        for (char& c : line) if (c == ',') c = ' ';
        std::istringstream values(line);
        Pose p;
        double qw, qx, qy, qz;
        if (!(values >> p.time >> p.t.x() >> p.t.y() >> p.t.z() >> qw >> qx >> qy >> qz))
            throw std::runtime_error("Bad pose on line " + std::to_string(line_number) + " of " + path.string());
        p.q = Eigen::Quaterniond(qw, qx, qy, qz);
        poses.push_back(p);
    }
    return poses;
}
