#include <gtest/gtest.h>

#include <filesystem>
#include <vector>

#include "core/pcd.hpp"
#include "external_lib/PointCloudViewer_MOD.hpp"

namespace fs = std::filesystem;

// savePCD output must load back through CloudPeek's readPCD: metres, real colors.
TEST(PCD, RoundTripsThroughCloudPeek) {
    Eigen::Matrix<float, 6, Eigen::Dynamic> cloud(6, 3);
    cloud.col(0) << 1000.0f, -2000.0f, 500.0f, 255.0f, 0.0f, 0.0f;
    cloud.col(1) << 0.0f, 250.0f, -750.0f, 10.4f, 200.6f, 30.0f;    // averaged colors get rounded
    cloud.col(2) << -1.0f, 0.0f, 1.0f, 300.0f, -5.0f, 128.0f;        // out-of-range colors get clamped

    const fs::path path = fs::temp_directory_path() / "vio_test_pcd" / "map.pcd";
    fs::remove_all(path.parent_path());
    ASSERT_TRUE(savePCD(path, cloud));

    std::vector<Point> points;
    ASSERT_TRUE(readPCD(path.string(), points));
    ASSERT_EQ(points.size(), 3u);

    EXPECT_FLOAT_EQ(points[0].x, 1.0f);
    EXPECT_FLOAT_EQ(points[0].y, -2.0f);
    EXPECT_FLOAT_EQ(points[0].z, 0.5f);
    EXPECT_EQ(points[0].r, 255);
    EXPECT_EQ(points[0].g, 0);
    EXPECT_EQ(points[0].b, 0);

    EXPECT_FLOAT_EQ(points[1].z, -0.75f);
    EXPECT_EQ(points[1].r, 10);
    EXPECT_EQ(points[1].g, 201);
    EXPECT_EQ(points[1].b, 30);

    EXPECT_FLOAT_EQ(points[2].x, -0.001f);
    EXPECT_EQ(points[2].r, 255);
    EXPECT_EQ(points[2].g, 0);
    EXPECT_EQ(points[2].b, 128);

    fs::remove_all(path.parent_path());
}
