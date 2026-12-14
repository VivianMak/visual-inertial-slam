#pragma once

#include "core/types.hpp"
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

    /**
     * @brief Validate the matching radius and voxel width, both measured in mm.
     * @throws std::invalid_argument If either distance is nonfinite or not positive.
     */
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

    /**
     * @brief Add one XYZ/RGB sample to the double-precision sum and increment its count.
     * @param point A finite [X,Y,Z,R,G,B] sample; XYZ is in mm.
     */
    void add(const Point& point) {
        sum += point.cast<double>();
        ++count;
    }
    /**
     * @brief Compute the arithmetic mean of all accumulated XYZ and RGB values.
     * @return One float sample with the same units as the inputs.
     * @pre At least one sample has been added.
     */
    Point average() const {
        return (sum / static_cast<double>(count)).cast<float>();
    }
};

struct Cell {
    int64_t x, y, z;
    /** @brief Return whether all three spatial-cell coordinates match. */
    bool operator==(const Cell& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};
struct CellHash {
    /** @brief Hash all three cell coordinates for use in spatial lookup tables. */
    std::size_t operator()(const Cell& cell) const {
        std::size_t hash = std::hash<int64_t>{}(cell.x);
        hash ^= std::hash<int64_t>{}(cell.y) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
        hash ^= std::hash<int64_t>{}(cell.z) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
        return hash;
    }
};
/**
 * @brief Find the spatial bin containing a 3D point using floor(point / size).
 * @param point XYZ coordinates in mm; negative coordinates are supported.
 * @param size Positive, finite bin width in mm.
 * @return Integer cell coordinates, or nullopt for nonfinite/out-of-range coordinates.
 */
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

/**
 * @brief Reduce dense samples to one averaged XYZ/RGB point per occupied voxel.
 * @param cloud A 6xN cloud of [X,Y,Z,R,G,B] columns, with XYZ in mm.
 * @param size Positive, finite voxel width in mm.
 * @return A new cloud of voxel means; nonfinite or unindexable samples are ignored.
 * @note Does not treat world Z as depth or reject finite points behind the world origin.
 */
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

/**
 * @brief Filter invalid camera-local samples and transform surviving XYZ into world space.
 * @param frame A local XYZ/RGB cloud and its camera-to-world transformation matrix.
 * @return A world-space cloud in mm, with RGB clamped to 0..255. Samples with
 *         nonfinite values or nonpositive local Z are discarded before transforming;
 *         nonfinite transformed samples are also discarded.
 * @throws std::invalid_argument If the world transform contains nonfinite values.
 * @note World Z may legitimately be zero or negative; only local Z represents depth.
 */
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
    /**
     * @brief Build a spatial index for nearest-neighbor searches within a fixed radius.
     * @param cloud Borrowed point matrix, with XYZ coordinates in mm.
     * @param radius Positive, finite search radius and cell width in mm.
     * @param count Number of initial columns to index; negative means all columns.
     * @pre cloud outlives this index, and indexed point positions remain unchanged
     *      while it is queried. Additional columns can be indexed with insert().
     */
    RadiusIndex(const PointCloudMatrix& cloud, float radius, Eigen::Index count = -1)
        : cloud_(cloud), radius_(radius) {
        const Eigen::Index size = count < 0 ? cloud.cols() : std::min(count, cloud.cols());
        for (Eigen::Index i=0; i<size; ++i) insert(i);
    }
    /**
     * @brief Index an existing cloud column, ignoring unindexable coordinates.
     * @param i Valid column index in the borrowed cloud.
     * @note Existing point positions must not move after they have been indexed.
     */
    void insert(Eigen::Index i) {
        if (auto key = cellFor(cloud_.col(i).head<3>(), radius_))
            cells_[*key].push_back(i);
    }
    /**
     * @brief Find the closest indexed point within the configured radius, inclusively.
     * @param query XYZ position in mm.
     * @return A cloud column index, or nullopt if no point is near enough or query is invalid.
     */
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

/**
 * @brief Confirm overlapping points between two accepted frames in world coordinates.
 * @param first First local cloud with its camera-to-world transform.
 * @param second Second local cloud with its camera-to-world transform.
 * @param options Matching radius and voxel width, in mm.
 * @return A world-space 6xN cloud averaging XYZ/RGB for mutual nearest neighbors
 *         within the matching radius after voxel downsampling. Unmatched points
 *         are discarded; an empty or nonoverlapping pair contributes no points.
 * @throws std::invalid_argument If fusion options or a frame transform are invalid.
 */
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
    /**
     * @brief Create an empty global map using the supplied fusion distances in mm.
     * @param options Matching radius for deduplication and voxel width for downsampling.
     * @throws std::invalid_argument If either fusion distance is nonfinite or not positive.
     */
    explicit ConfirmedPointCloudMap(PointCloudFusionOptions options = {}) : options_(options) {
        options_.validate();
    }
    /**
     * @brief Access the current global XYZ/RGB cloud, with positions in mm.
     * @return A borrowed const matrix reference; contents change after merging or clearing.
     */
    const PointCloudMatrix& points() const { return points_; }
    /**
     * @brief Access averaging weights corresponding to the global cloud's columns.
     * @return A borrowed weight vector; each contributing pair sample adds two observations.
     * @note These are fusion weights after downsampling, not raw pixel counts.
     */
    const std::vector<double>& observationWeights() const { return weights_; }
    /** @brief Return how many downsampled inputs updated existing map points in the last merge. */
    std::size_t lastMatchedCount() const { return last_matched_; }
    /** @brief Return how many new map columns were added by the last merge after deduplication. */
    std::size_t lastAddedCount() const { return last_added_; }

    /**
     * @brief Merge a pair-confirmed world cloud into the persistent global map.
     * @param pair A 6xN world-space XYZ/RGB cloud in mm, already confirmed by two frames.
     * @return Number of valid, voxel-averaged input samples processed, not the number
     *         of new map points. Returns zero when there are no valid inputs.
     * @note Updates nearby map points with weighted averages and adds averaged representatives
     *       for new locations. Incoming duplicates are grouped before insertion. Each pair
     *       sample has weight two. Updates the last-match/add counters; world Z is not depth.
     */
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
    /**
     * @brief Remove all map points and averaging weights and reset merge counters.
     * @note Fusion options are preserved so the map can be seeded by a new confirmed pair.
     */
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
