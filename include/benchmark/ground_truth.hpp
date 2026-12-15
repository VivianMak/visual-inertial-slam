#pragma once

// Mark how far the camera has really moved during a ./slam run, to benchmark PnP translation against it.
// Turn on with RECORD_GROUND_TRUTH in core/params.hpp. While SLAM runs, move the camera one step
// (GROUND_TRUTH_STEP_MM) along one axis, hold still, and press Enter. Each press is stamped with the latest
// pose and saved next to the poses as MMDD_HHMMSS_truth.csv. Compare with
// utils/benchmark_helper/plot_translation_error.py, which picks the axis.

#include <atomic>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <optional>
#include <print>
#include <string>
#include <thread>
#include <vector>

#include <poll.h>
#include <unistd.h>

class GroundTruthLogger {
public:
    // Starts reading the terminal only when enabled; otherwise every call does nothing.
    GroundTruthLogger(bool enabled, double step_mm) : enabled(enabled), step_mm(step_mm) {
        if (!enabled) return;
        std::println("[TRUTH] Move {:g} mm along one axis, hold still, press Enter. Repeat.", step_mm);
        reader = std::thread(&GroundTruthLogger::readLoop, this);
    }

    ~GroundTruthLogger() {
        running = false;
        if (reader.joinable()) reader.join();
    }

    GroundTruthLogger(const GroundTruthLogger&) = delete;
    GroundTruthLogger& operator=(const GroundTruthLogger&) = delete;

    // Newest pose in pose_history; each Enter is stamped with it.
    void setLatest(std::size_t pose_index, double time) {
        if (!enabled) return;
        std::lock_guard lock(mutex);
        latest = Mark{.time = time, .pose_index = pose_index};
    }

    // Write time_s, pose_index, distance_mm per Enter, e.g. to data/poses/MMDD_HHMMSS_truth.csv.
    void save(const std::filesystem::path& path) const {
        if (!enabled) return;
        std::lock_guard lock(mutex);
        if (marks.empty()) {
            std::println("[TRUTH] Enter never pressed; nothing to save.");
            return;
        }

        std::ofstream file(path);
        file << std::setprecision(std::numeric_limits<double>::max_digits10);
        file << "# time_s,pose_index,distance_mm\n";
        for (const Mark& m : marks)
            file << m.time << ',' << m.pose_index << ',' << m.distance_mm << '\n';
        if (file) std::println("[TRUTH] Saved {} steps to {}", marks.size(), path.string());
        else      std::println(stderr, "[TRUTH] Failed to save steps to {}", path.string());
    }

private:
    struct Mark {
        double time = 0.0;
        std::size_t pose_index = 0;
        double distance_mm = 0.0;   // total distance from the start
    };

    // Poll stdin so the thread notices shutdown (Ctrl+C) instead of blocking on a read forever.
    void readLoop() {
        while (running) {
            pollfd fd{.fd = STDIN_FILENO, .events = POLLIN, .revents = 0};
            if (poll(&fd, 1, 100) <= 0) continue;   // timeout, or interrupted by a signal

            char buffer[256];
            const ssize_t n = read(STDIN_FILENO, buffer, sizeof(buffer));
            if (n <= 0) return;                     // stdin closed
            for (ssize_t i = 0; i < n; ++i)
                if (buffer[i] == '\n') step();      // anything typed before Enter is ignored
        }
    }

    void step() {
        std::lock_guard lock(mutex);
        if (!latest) {
            std::println("[TRUTH] No pose yet; wait for tracking to start, then press Enter again");
            return;
        }
        Mark mark = *latest;
        mark.distance_mm = step_mm * static_cast<double>(marks.size() + 1);
        marks.push_back(mark);
        std::println("[TRUTH #{}] {:g} mm at pose {}", marks.size(), mark.distance_mm, mark.pose_index);
        if (marks.size() > 1 && marks[marks.size() - 2].pose_index == mark.pose_index)
            std::println("[TRUTH] Warning: same pose as the last step; was Enter pressed twice?");
    }

    const bool enabled;
    const double step_mm;
    std::atomic<bool> running = true;
    mutable std::mutex mutex;
    std::optional<Mark> latest;
    std::vector<Mark> marks;
    std::thread reader;
};
