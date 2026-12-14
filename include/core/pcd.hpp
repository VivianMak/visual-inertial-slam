#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>

#include <Eigen/Core>

/**
 * @brief Write [X,Y,Z,R,G,B] columns as a binary PCD file that CloudPeek's readPCD can load.
 * @param path Output file; missing parent directories are created.
 * @param cloud_mm Columns of XYZ in millimetres and RGB in 0-255. Written as XYZ in metres.
 * @return Whether the whole file was written.
 */
inline bool savePCD(const std::filesystem::path& path,
                    const Eigen::Matrix<float, 6, Eigen::Dynamic>& cloud_mm) {
    std::error_code error;
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path(), error);
    if (error) return false;

    std::ofstream file(path, std::ios::binary);
    if (!file) return false;

    // readPCD only reads binary data and treats every field as a 4-byte value.
    const auto n = cloud_mm.cols();
    file << "# .PCD v0.7 - Point Cloud Data file format\n"
         << "VERSION 0.7\n"
         << "FIELDS x y z rgb\n"
         << "SIZE 4 4 4 4\n"
         << "TYPE F F F F\n"
         << "COUNT 1 1 1 1\n"
         << "WIDTH " << n << "\n"
         << "HEIGHT 1\n"
         << "VIEWPOINT 0 0 0 1 0 0 0\n"
         << "POINTS " << n << "\n"
         << "DATA binary\n";

    // Colors are averaged during fusion, so round and clamp before packing into 0x00RRGGBB.
    const auto channel = [](float value) {
        return static_cast<std::uint32_t>(std::clamp(std::lround(value), 0L, 255L));
    };
    for (Eigen::Index i = 0; i < n; ++i) {
        const std::uint32_t rgb = channel(cloud_mm(3, i)) << 16 |
                                  channel(cloud_mm(4, i)) << 8 | channel(cloud_mm(5, i));
        float point[4] = {cloud_mm(0, i) * 0.001f, cloud_mm(1, i) * 0.001f,
                          cloud_mm(2, i) * 0.001f, 0.0f};
        std::memcpy(&point[3], &rgb, sizeof(rgb));
        file.write(reinterpret_cast<const char*>(point), sizeof(point));
    }
    return static_cast<bool>(file);
}
