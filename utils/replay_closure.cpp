// Replay a saved ./slam run into the loop closure detector and plot it.
// Usage: ./replay_closure [path/to/MMDD_HHMMSS.csv]   (default: newest run in data/poses)
#include <exception>
#include <filesystem>
#include <iostream>

#include "loop_closure/replay_closure.hpp"

namespace fs = std::filesystem;

/* Most recently written pose file in dir, or an empty path if there is none. */
static fs::path newestPoses(const fs::path& dir) {
    fs::path newest;
    std::error_code error;
    for (const auto& entry : fs::directory_iterator(dir, error)) {
        const fs::path& file = entry.path();
        if (file.extension() != ".csv") continue;
        if (newest.empty() || fs::last_write_time(file) > fs::last_write_time(newest)) newest = file;
    }
    return newest;
}

int main(int argc, char** argv) {
    const fs::path path = argc > 1 ? fs::path(argv[1])
                                   : newestPoses(fs::path(PROJECT_ROOT) / "data" / "poses");
    if (path.empty()) {
        std::cerr << "No saved runs in data/poses. Run ./slam with SAVE_POSES = true first.\n";
        return 1;
    }

    try {
        const auto matches = LOOP_CLOSURE::replayLoopClosure(path);
        std::cout << path.filename().string() << ": " << matches.size() << " loop closure(s)\n";
        for (const auto& [current, matched] : matches)
            std::cout << "  pose " << current << " -> pose " << matched << '\n';
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
