#pragma once

#include "../types.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <vector>

// Columns contain [X, Y, Z, R, G, B]; all spatial values are in millimetres.
using PointCloudMatrix = Eigen::Matrix<float, 6, Eigen::Dynamic>;

struct PointCloudFusionOptions {
    float match_distance_mm = 50.0f; // Maximum distance for confirming or updating a point.
    float voxel_size_mm = 20.0f;     // Downsample dense clouds before matching.

    void validate() const {
        if (!std::isfinite(match_distance_mm) || match_distance_mm <= 0 ||
            !std::isfinite(voxel_size_mm) || voxel_size_mm <= 0)
            throw std::invalid_argument("Fusion distances must be finite and positive");
    }
};

namespace pointcloud_fusion_detail {
using Point = Eigen::Matrix<float, 6, 1>;
using Sum = Eigen::Matrix<double, 6, 1>;

// Accumulate in double precision; use the same averaging rule for XYZ and RGB.
struct PointAccumulator {
    Sum sum = Sum::Zero();
    std::size_t count = 0;

    void add(const Point& point) {
        sum += point.cast<double>();
        ++count;
    }
    Point average() const {
        return (sum / static_cast<double>(count)).cast<float>();
    }
};

struct Cell {
    int64_t x, y, z;
    bool operator==(const Cell& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};
struct CellHash {
    std::size_t operator()(const Cell& cell) const {
        std::size_t hash = std::hash<int64_t>{}(cell.x);
        hash ^= std::hash<int64_t>{}(cell.y) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
        hash ^= std::hash<int64_t>{}(cell.z) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
        return hash;
    }
};
inline std::optional<Cell> cellFor(const Eigen::Vector3f& point, float size) {
    int64_t coordinates[3];
    for (int axis=0; axis<3; ++axis) {
        const double value = std::floor(static_cast<double>(point[axis])/size);
        // Leave space for neighboring cells; avoid undefined integer conversions.
        if (!std::isfinite(value) || value <= -9.0e18 || value >= 9.0e18) return std::nullopt;
        coordinates[axis] = static_cast<int64_t>(value);
    }
    return Cell{coordinates[0], coordinates[1], coordinates[2]};
}

// Average dense samples within small spatial bins before nearest-neighbor matching.
inline PointCloudMatrix voxelAverage(const PointCloudMatrix& cloud, float size) {
    std::unordered_map<Cell, std::size_t, CellHash> cells;
    std::vector<PointAccumulator> bins;
    for (Eigen::Index i=0; i<cloud.cols(); ++i) {
        const Point point = cloud.col(i);
        if (!point.allFinite()) continue;
        const auto key = cellFor(point.head<3>(), size);
        if (!key) continue;
        auto [it, inserted] = cells.emplace(*key, bins.size());
        if (inserted) bins.emplace_back();
        bins[it->second].add(point);
    }
    PointCloudMatrix result(6, bins.size());
    for (std::size_t i=0; i<bins.size(); ++i)
        result.col(i) = bins[i].average();
    return result;
}

// Only camera-local Z is depth. World Z may legitimately be zero or negative.
inline PointCloudMatrix validWorldPoints(const FramePointcloud& frame) {
    if (!frame.transformation_matrix.allFinite())
        throw std::invalid_argument("Frame has a non-finite world transform");
    const auto& local = frame.untransformed_frame_pointcloud;
    PointCloudMatrix world(6, local.cols());
    Eigen::Index count = 0;
    for (Eigen::Index i=0; i<local.cols(); ++i) {
        Point point = local.col(i);
        if (!point.allFinite() || point[2] <= 0) continue;
        point.head<3>() = (frame.transformation_matrix.block<3,3>(0,0) *
                          point.head<3>() + frame.transformation_matrix.block<3,1>(0,3)).eval();
        if (!point.allFinite()) continue;
        point.tail<3>() = point.tail<3>().cwiseMax(0.0f).cwiseMin(255.0f);
        world.col(count++) = point;
    }
    world.conservativeResize(Eigen::NoChange, count);
    return world;
}

// Hash by radius-sized cells, so a nearest-neighbor query only visits 27 cells.
// The referenced cloud must stay unchanged while this index is being searched.
class RadiusIndex {
public:
    RadiusIndex(const PointCloudMatrix& cloud, float radius, Eigen::Index count = -1)
        : cloud_(cloud), radius_(radius) {
        const Eigen::Index size = count < 0 ? cloud.cols() : std::min(count, cloud.cols());
        for (Eigen::Index i=0; i<size; ++i) insert(i);
    }
    void insert(Eigen::Index i) {
        if (auto key = cellFor(cloud_.col(i).head<3>(), radius_))
            cells_[*key].push_back(i);
    }
    std::optional<Eigen::Index> nearest(const Eigen::Vector3f& query) const {
        auto key = cellFor(query, radius_);
        if (!key) return std::nullopt;
        const double radius_squared = static_cast<double>(radius_) * radius_;
        double best_distance = radius_squared;
        std::optional<Eigen::Index> best;
        for (int x=-1; x<=1; ++x)
            for (int y=-1; y<=1; ++y)
                for (int z=-1; z<=1; ++z) {
                    auto it = cells_.find(Cell{key->x+x, key->y+y, key->z+z});
                    if (it == cells_.end()) continue;
                    for (auto i : it->second) {
                        const double distance =
                            (cloud_.col(i).head<3>().cast<double>() - query.cast<double>()).squaredNorm();
                        if (distance < best_distance || (!best && distance <= best_distance)) {
                            best_distance = distance;
                            best = i;
                        }
                    }
                }
        return best;
    }
private:
    const PointCloudMatrix& cloud_;
    float radius_;
    std::unordered_map<Cell, std::vector<Eigen::Index>, CellHash> cells_;
};
} // namespace pointcloud_fusion_detail

// Fuse two newly accepted frames in world coordinates. Keep only mutual nearest
// neighbors within match_distance_mm; average XYZ and RGB, discard unmatched points.
inline PointCloudMatrix mergePointClouds(
    const FramePointcloud& first, const FramePointcloud& second,
    const PointCloudFusionOptions& options = {})
{
    options.validate();
    using namespace pointcloud_fusion_detail;
    const auto a = voxelAverage(validWorldPoints(first), options.voxel_size_mm);
    const auto b = voxelAverage(validWorldPoints(second), options.voxel_size_mm);
    RadiusIndex index_a(a, options.match_distance_mm), index_b(b, options.match_distance_mm);
    PointCloudMatrix result(6, std::min(a.cols(), b.cols()));
    Eigen::Index count = 0;
    for (Eigen::Index i=0; i<a.cols(); ++i) {
        const auto j = index_b.nearest(a.col(i).head<3>());
        if (!j) continue;
        const auto back = index_a.nearest(b.col(*j).head<3>());
        if (back && *back == i)
            result.col(count++) = 0.5f*a.col(i) + 0.5f*b.col(*j);
    }
    result.conservativeResize(Eigen::NoChange, count);
    return result;
}

// Confirmed pairs update nearby global samples rather than adding duplicates.
// New locations are added only after surviving the two-frame confirmation step.
class ConfirmedPointCloudMap {
public:
    explicit ConfirmedPointCloudMap(PointCloudFusionOptions options = {}) : options_(options) {
        options_.validate();
    }
    const PointCloudMatrix& points() const { return points_; }
    const std::vector<double>& observationWeights() const { return weights_; }
    std::size_t lastMatchedCount() const { return last_matched_; }
    std::size_t lastAddedCount() const { return last_added_; }

    // Input must already be pair-confirmed in world coordinates; no depth test
    // is applied to world Z, which can legitimately be negative.
    std::size_t mergeConfirmed(const PointCloudMatrix& pair) {
        using namespace pointcloud_fusion_detail;
        last_matched_ = last_added_ = 0;
        const auto incoming = voxelAverage(pair, options_.voxel_size_mm);
        if (incoming.cols() == 0) return 0;
        RadiusIndex index(points_, options_.match_distance_mm);
        std::unordered_map<Eigen::Index, PointAccumulator> contributions;

        // Keep new-location representatives separate until all old-map searches
        // finish. An incoming dense cluster should add only one global sample.
        PointCloudMatrix novel(6, incoming.cols());
        RadiusIndex novel_index(novel, options_.match_distance_mm, 0);
        std::vector<PointAccumulator> new_contributions;
        for (Eigen::Index i=0; i<incoming.cols(); ++i) {
            if (const auto match = index.nearest(incoming.col(i).head<3>())) {
                contributions[*match].add(incoming.col(i));
                ++last_matched_;
            } else if (const auto match = novel_index.nearest(incoming.col(i).head<3>())) {
                new_contributions[*match].add(incoming.col(i));
            } else {
                const Eigen::Index id = new_contributions.size();
                novel.col(id) = incoming.col(i);
                new_contributions.emplace_back();
                new_contributions.back().add(incoming.col(i));
                novel_index.insert(id);
            }
        }
        // Apply updates after all searches: moving map points earlier would make
        // the spatial index stale and make results depend on processing order.
        // Each pair-confirmed sample represents two frame observations.
        for (const auto& entry : contributions) {
            const auto i = entry.first;
            const auto& contribution = entry.second;
            const double weight = 2.0*contribution.count;
            points_.col(i) = ((weights_[i]*points_.col(i).cast<double>() +
                2.0*contribution.sum) / (weights_[i]+weight)).cast<float>();
            weights_[i] += weight;
        }
        const Eigen::Index old_size = points_.cols();
        last_added_ = new_contributions.size();
        points_.conservativeResize(Eigen::NoChange, old_size + last_added_);
        for (std::size_t i=0; i<new_contributions.size(); ++i) {
            const auto& contribution = new_contributions[i];
            points_.col(old_size+i) = contribution.average();
            weights_.push_back(2.0*contribution.count);
        }
        return incoming.cols();
    }
    void clear() {
        points_.resize(6,0); weights_.clear();
        last_matched_ = last_added_ = 0;
    }
private:
    PointCloudFusionOptions options_;
    PointCloudMatrix points_{6,0};
    std::vector<double> weights_;
    std::size_t last_matched_ = 0, last_added_ = 0;
};
