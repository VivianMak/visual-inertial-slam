#pragma once

#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <print>
#include <sstream>
#include <stdexcept>
#include <string>
#include <Eigen/Geometry>

#include "core/types.hpp"

/* Print translation and rotation as a single turn (angle about a unit axis), easier to picture than a quaternion. */
inline void printPose(const Pose& pose, bool print_time = true) {

    if (print_time) std::println("t = {:.3f} s", pose.time);

    // Eigen keeps the angle in [0, 180] deg; identity gives 0 deg about x
    const Eigen::AngleAxisd rot(pose.q);
    std::println("  t [mm]   x {:>9.1f}   y {:>9.1f}   z {:>9.1f}", pose.t.x(), pose.t.y(), pose.t.z());
    std::println("  rot      {:.1f} deg about ({:.3f}, {:.3f}, {:.3f})",
                 rot.angle() * 180.0 / std::numbers::pi, rot.axis().x(), rot.axis().y(), rot.axis().z());
}

/* Print a formatted matrix. */
inline void printMat(const Pose& mat) {

    // print time
    std::println("t = {:.3f} s", mat.time);

    // print full 4x4, fixed width + 3 decimals so columns line up (translation in mm fits up to -99999.999)
    const Eigen::Matrix4d m = mat.toIsometry().matrix();
    for (int r = 0; r < 3; ++r) {
        std::println("  [{:>10.3f} {:>10.3f} {:>10.3f} {:>10.3f} ]", m(r, 0), m(r, 1), m(r, 2), m(r, 3));
    }
    // homogeneous row is always 0 0 0 1: no decimals, digit lined up with the units column above
    std::println("  [{:>6}     {:>6}     {:>6}     {:>6}     ]", 0, 0, 0, 1);

    printPose(mat, false);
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
