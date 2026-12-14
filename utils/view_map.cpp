// View a map saved by SLAM (SAVE_PCD in core/params.hpp) in the modified CloudPeek,
// with its real colors and, if saved alongside it, the camera path.
// Usage: ./view_map [path/to/MMDD_HHMMSS.pcd]   (default: newest map in data/maps)
#include <filesystem>
#include <iostream>
#include <vector>

#include "external_lib/PointCloudViewer_MOD.hpp"
#include "slam/visualizations.hpp"

namespace fs = std::filesystem;

/* Path of the camera path saved next to a map: MMDD_HHMMSS.pcd -> MMDD_HHMMSS_trajectory.pcd */
static fs::path trajectoryFor(const fs::path& map) {
    return map.parent_path() / (map.stem().string() + "_trajectory.pcd");
}

static bool isTrajectory(const fs::path& file) {
    return file.stem().string().ends_with("_trajectory");
}

/* Most recently written map in dir, or an empty path if there is none. */
static fs::path newestMap(const fs::path& dir) {
    fs::path newest;
    std::error_code error;
    for (const auto& entry : fs::directory_iterator(dir, error)) {
        const fs::path& file = entry.path();
        if (file.extension() != ".pcd" || isTrajectory(file)) continue;
        if (newest.empty() || fs::last_write_time(file) > fs::last_write_time(newest)) newest = file;
    }
    return newest;
}

/* Saved points are world coordinates in metres; move them into CloudPeek's display axes like the live view. */
static void toViewer(std::vector<Point>& points) {
    for (Point& p : points) {
        const Eigen::Vector3f v = toViewerFrame({p.x, p.y, p.z});
        p.x = v.x();
        p.y = v.y();
        p.z = v.z();
    }
}

int main(int argc, char** argv) {
    const fs::path map = argc > 1 ? fs::path(argv[1])
                                  : newestMap(fs::path(PROJECT_ROOT) / "data" / "maps");
    if (map.empty()) {
        std::cerr << "No saved maps in data/maps. Run SLAM with SAVE_PCD = true first.\n";
        return 1;
    }

    std::vector<Point> points;
    if (!readPCD(map.string(), points)) return 1;
    toViewer(points);

    PointCloudViewer viewer{1280, 720, "Saved Map + Camera Path (cyan path, red camera)"};
    viewer.setPoints(points);

    const fs::path trajectory = trajectoryFor(map);
    std::vector<Point> path;
    if (fs::exists(trajectory) && readPCD(trajectory.string(), path)) {
        toViewer(path);
        for (const Point& p : path) viewer.appendTrajectoryPoint(p);
    } else {
        std::cout << "No camera path found at " << trajectory << "; showing the map only.\n";
    }

    // Draw until the window is closed.
    while (viewer.renderOnce()) {}
    return 0;
}
