#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <vector>

#include "imu/imu.hpp"

// SLAM::update_pose_history and the pose / transform histories are private, and SLAM::run needs a camera.
// Everything slam.hpp pulls in is already included above, so this only opens up the SLAM class itself.
#define private public
#include "slam/slam.hpp"
#undef private

namespace {

// sqrt(0.5) = cos(45 deg) = sin(45 deg): the nonzero quaternion components of a +-90 deg turn
const double kS = std::sqrt(0.5);

Eigen::Matrix3d mat3(double a, double b, double c,
                     double d, double e, double f,
                     double g, double h, double i)
{
    Eigen::Matrix3d m;
    m << a, b, c,
         d, e, f,
         g, h, i;
    return m;
}

// Hand-derived rotation: unit quaternion (w, x, y, z), its rotation matrix, and trace(R) = 1 + 2 cos(angle)
struct Turn {
    const char* name;
    Eigen::Quaterniond q;
    Eigen::Matrix3d R;
    double trace;
};

const Turn kTurns[] = {
    {"x +90",  Eigen::Quaterniond(kS,  kS, 0, 0),  mat3(1, 0, 0,   0, 0, -1,  0, 1, 0),   1.0},
    {"x -90",  Eigen::Quaterniond(kS, -kS, 0, 0),  mat3(1, 0, 0,   0, 0, 1,   0, -1, 0),  1.0},
    {"x 180",  Eigen::Quaterniond(0,   1,  0, 0),  mat3(1, 0, 0,   0, -1, 0,  0, 0, -1), -1.0},
    {"y +90",  Eigen::Quaterniond(kS, 0,  kS, 0),  mat3(0, 0, 1,   0, 1, 0,   -1, 0, 0),  1.0},
    {"y -90",  Eigen::Quaterniond(kS, 0, -kS, 0),  mat3(0, 0, -1,  0, 1, 0,   1, 0, 0),   1.0},
    {"y 180",  Eigen::Quaterniond(0,  0,   1, 0),  mat3(-1, 0, 0,  0, 1, 0,   0, 0, -1), -1.0},
    {"z +90",  Eigen::Quaterniond(kS, 0, 0,  kS),  mat3(0, -1, 0,  1, 0, 0,   0, 0, 1),   1.0},
    {"z -90",  Eigen::Quaterniond(kS, 0, 0, -kS),  mat3(0, 1, 0,   -1, 0, 0,  0, 0, 1),   1.0},
    {"z 180",  Eigen::Quaterniond(0,  0, 0,   1),  mat3(-1, 0, 0,  0, -1, 0,  0, 0, 1),  -1.0},
    // 45 deg about z: quaternion is (cos 22.5, 0, 0, sin 22.5), matrix entries are cos 45 = sin 45
    {"z 45",
     Eigen::Quaterniond(std::cos(std::numbers::pi / 8), 0, 0, std::sin(std::numbers::pi / 8)),
     mat3(kS, -kS, 0,  kS, kS, 0,  0, 0, 1),
     1.0 + std::sqrt(2.0)},
};

// Angle (rad) of the rotation taking a to b; q and -q are the same rotation so they are 0 apart
double angleBetween(const Eigen::Quaterniond& a, const Eigen::Quaterniond& b)
{
    const Eigen::Quaterniond d = a * b.conjugate();
    return 2.0 * std::atan2(d.vec().norm(), std::abs(d.w()));
}

::testing::AssertionResult matrixNear(const Eigen::MatrixXd& got, const Eigen::MatrixXd& want, double tol)
{
    if(got.isApprox(want, tol)) return ::testing::AssertionSuccess();
    return ::testing::AssertionFailure() << "got:\n" << got << "\nwant:\n" << want;
}

// One imu sample as the device reports it: raw rotation vector (i, j, k, real) at a device time in seconds
struct RawReading {
    double time;
    float i, j, k, real;
};

// Raw reading of the quaternion q (dai's i, j, k, real are Eigen's x, y, z, w)
RawReading rawFrom(double time, const Eigen::Quaterniond& q)
{
    return {time,
            static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()),
            static_cast<float>(q.w())};
}

// A device message with one packet per reading, every sensor in a packet stamped with that reading's time
std::shared_ptr<dai::IMUData> makeImuData(const std::vector<RawReading>& readings)
{
    auto data = std::make_shared<dai::IMUData>();
    for(const auto& r : readings) {
        const auto sec = static_cast<std::int64_t>(std::floor(r.time));
        const auto nsec = static_cast<std::int64_t>(std::llround((r.time - std::floor(r.time)) * 1e9));
        const dai::Timestamp stamp{sec, nsec};

        dai::IMUPacket pkt;
        pkt.acceleroMeter.tsDevice = stamp;
        pkt.gyroscope.tsDevice = stamp;
        pkt.magneticField.tsDevice = stamp;
        pkt.rotationVector.tsDevice = stamp;

        pkt.rotationVector.i = r.i;
        pkt.rotationVector.j = r.j;
        pkt.rotationVector.k = r.k;
        pkt.rotationVector.real = r.real;

        data->packets.push_back(pkt);
    }
    return data;
}

// Pose estimate (SLAM starts at the identity pose) after the imu reads orientation `base`, then `base * turn`
Pose poseAfterTurn(const Eigen::Quaterniond& base, const Eigen::Quaterniond& turn)
{
    SLAM slam;
    slam.update_pose_history(Pose{.time = 1.0, .q = base}, Eigen::Vector3d::Zero());
    slam.update_pose_history(Pose{.time = 2.0, .q = base * turn}, Eigen::Vector3d::Zero());
    return slam.current_pose;
}

// Imu starting orientations to turn away from: none, and a generic one (120 deg about (1,1,1))
const Eigen::Quaterniond kBases[] = {
    Eigen::Quaterniond::Identity(),
    Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5),
};

} // namespace


/** Pose::toIsometry / Pose::fromIsometry match hand-derived 4x4 matrices and always give a unit quaternion. */
TEST(IMU, isometry_quaternion_transform)
{
    // Testing the helper functions in the pose struct

    // Hand-derived fixtures: unit quaternion (w, x, y, z), its rotation matrix, and a translation
    struct Fixture {
        const char* name;
        Eigen::Quaterniond q;
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
    };

    const double s = std::sqrt(0.5);
    const double time = 42.5;

    const Fixture fixtures[] = {
        // 90 deg about +z: x -> y, y -> -x, z -> z
        {"90 deg about z",
         Eigen::Quaterniond(s, 0.0, 0.0, s),
         (Eigen::Matrix3d() << 0, -1, 0,
                               1,  0, 0,
                               0,  0, 1).finished(),
         Eigen::Vector3d(1.0, 2.0, 3.0)},

        // 120 deg about (1,1,1): cyclic axis permutation x -> y -> z -> x, not planar
        {"120 deg about (1,1,1)",
         Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5),
         (Eigen::Matrix3d() << 0, 0, 1,
                               1, 0, 0,
                               0, 1, 0).finished(),
         Eigen::Vector3d(-4.0, 0.5, 7.0)},
    };

    for(const auto& f : fixtures) {
        SCOPED_TRACE(f.name);

        // 4x4 transform: rotation block R, translation column t, bottom row [0 0 0 1]
        Eigen::Matrix4d expected = Eigen::Matrix4d::Identity();
        expected.topLeftCorner<3, 3>() = f.R;
        expected.topRightCorner<3, 1>() = f.t;

        // Pose -> Isometry
        Pose pose{.time = time, .q = f.q, .t = f.t};
        EXPECT_TRUE(matrixNear(pose.toIsometry().matrix(), expected, 1e-12));

        // Isometry -> Pose
        Eigen::Isometry3d T;
        T.matrix() = expected;
        Pose back = Pose::fromIsometry(time, T);

        EXPECT_DOUBLE_EQ(back.time, time);
        EXPECT_TRUE(back.t.isApprox(f.t, 1e-12));
        EXPECT_LT(angleBetween(back.q, f.q), 1e-9);

        // A matrix that drifted slightly off a pure rotation still gives a unit quaternion
        Eigen::Isometry3d drifted = T;
        drifted.linear() *= 1.01;
        EXPECT_NEAR(Pose::fromIsometry(time, drifted).q.norm(), 1.0, 1e-12);
    }
}


/** Pose::fromIsometry recovers the right quaternion for +-90 and 180 deg turns about each axis, and for 45 deg. */
TEST(IMU, rotation_matrix_to_quaternion)
{
    for(const auto& turn : kTurns) {
        SCOPED_TRACE(turn.name);

        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = turn.R;

        const Eigen::Quaterniond q = Pose::fromIsometry(0.0, T).q;

        EXPECT_LT(angleBetween(q, turn.q), 1e-9);
        EXPECT_NEAR(q.norm(), 1.0, 1e-12);
    }
}


/** ImuBuffer::imu2transform maps the raw (i, j, k, real) reading onto the pose's quaternion and device time. */
TEST(IMU, imu_reading_to_quaternion)
{
    // The raw readings are floats, so only expect single-precision agreement
    const double tol = 1e-6;

    auto check = [&](const char* name, const Eigen::Quaterniond& q) {
        SCOPED_TRACE(name);

        IMU::ImuBuffer buffer;
        auto pose = buffer.imu2transform(makeImuData({rawFrom(12.5, q)}));

        ASSERT_TRUE(pose.has_value());
        EXPECT_LT(angleBetween(pose->q, q), tol);
        EXPECT_NEAR(pose->q.norm(), 1.0, 1e-12);
        EXPECT_DOUBLE_EQ(pose->time, 12.5);
    };

    for(const auto& turn : kTurns) check(turn.name, turn.q);

    // No two components equal, so any mix-up of i, j, k, real shows: (w, x, y, z) = (1, 2, 4, 10) / 11
    check("generic", Eigen::Quaterniond(1.0 / 11, 2.0 / 11, 4.0 / 11, 10.0 / 11));
}


/** An imu reading becomes the expected 3x3 rotation matrix through Pose::toIsometry, for each hand-derived turn. */
TEST(IMU, rotation_vector_to_matrix)
{
    // from the imu's raw i,j,k,real readings
    // check if the rotation vector is matched

    for(const auto& turn : kTurns) {
        SCOPED_TRACE(turn.name);

        IMU::ImuBuffer buffer;
        auto pose = buffer.imu2transform(makeImuData({rawFrom(1.0, turn.q)}));

        ASSERT_TRUE(pose.has_value());
        EXPECT_TRUE(matrixNear(pose->toIsometry().linear(), turn.R, 1e-6));
    }
}


/** A raw reading that is not unit length (a scaled quaternion) still gives a unit-length pose quaternion. */
TEST(IMU, imu_reading_normalizes_quaternion)
{
    // (0, 0, k, real) with k == real points at a 90 deg turn about z, however long it is
    for(float scale : {0.1f, 1.0f, 3.0f}) {
        SCOPED_TRACE(scale);

        IMU::ImuBuffer buffer;
        auto pose = buffer.imu2transform(makeImuData({{1.0, 0.0f, 0.0f, scale, scale}}));

        ASSERT_TRUE(pose.has_value());
        EXPECT_NEAR(pose->q.norm(), 1.0, 1e-12);
        EXPECT_LT(angleBetween(pose->q, Eigen::Quaterniond(kS, 0, 0, kS)), 1e-6);
    }
}


/** With several packets in one message, the pose comes from the newest packet. */
TEST(IMU, imu_reading_latest_packet_wins)
{
    const Eigen::Quaterniond older = kTurns[6].q;   // z +90
    const Eigen::Quaterniond newer = kTurns[0].q;   // x +90

    IMU::ImuBuffer buffer;
    auto pose = buffer.imu2transform(makeImuData({rawFrom(1.0, older), rawFrom(2.5, newer)}));

    ASSERT_TRUE(pose.has_value());
    EXPECT_LT(angleBetween(pose->q, newer), 1e-6);
    EXPECT_DOUBLE_EQ(pose->time, 2.5);
}


/** Once the buffer is full it drops the oldest readings, so the newest is still the one returned. */
TEST(IMU, imu_buffer_drops_oldest_not_newest)
{
    // Strictly more packets than the buffer holds, each stamped with its index in seconds
    const int n = static_cast<int>(IMU::kMaxReadings) + 5;
    std::vector<RawReading> readings;
    for(int idx = 0; idx < n; ++idx) readings.push_back(rawFrom(idx, kTurns[6].q));

    IMU::ImuBuffer buffer;
    auto pose = buffer.imu2transform(makeImuData(readings));

    ASSERT_TRUE(pose.has_value());
    EXPECT_DOUBLE_EQ(pose->time, n - 1);
}


/** No pose comes out of a missing message or a message with no packets. */
TEST(IMU, imu_empty_reading_returns_nullopt)
{
    IMU::ImuBuffer buffer;

    EXPECT_FALSE(buffer.imu2transform(nullptr).has_value());
    EXPECT_FALSE(buffer.imu2transform(std::make_shared<dai::IMUData>()).has_value());
}


/** ImuBuffer::clear() forgets earlier readings, so an empty message afterwards gives no pose. */
TEST(IMU, imu_buffer_clear_restarts)
{
    IMU::ImuBuffer buffer;
    ASSERT_TRUE(buffer.imu2transform(makeImuData({rawFrom(1.0, kTurns[0].q)})).has_value());

    buffer.clear();

    EXPECT_FALSE(buffer.imu2transform(std::make_shared<dai::IMUData>()).has_value());
}


/** The first imu reading, whatever its absolute orientation, starts the pose estimate at the identity. */
TEST(IMU, update_pose_first_reading_is_identity)
{
    // create a simple example starting with pose 0,0,0

    SLAM slam;
    slam.update_pose_history(Pose{.time = 7.25, .q = Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5)},
                             Eigen::Vector3d::Zero());

    EXPECT_TRUE(matrixNear(slam.current_pose.toIsometry().matrix(), Eigen::Matrix4d::Identity(), 1e-12));
    EXPECT_DOUBLE_EQ(slam.current_pose.time, 7.25);

    ASSERT_EQ(slam.pose_history.size(), 1u);
    ASSERT_EQ(slam.transformation_history.size(), 1u);
    EXPECT_TRUE(matrixNear(slam.transformation_history[0].trans_mat.matrix(), Eigen::Matrix4d::Identity(), 1e-12));
}


/** Turning the imu by a known rotation moves the pose estimate by exactly that rotation, from any starting orientation. */
TEST(IMU, update_pose_relative_turns)
{
    // apply some relative transformation and see if its expected

    // check simple 90, -90, 180 degree turn

    for(const auto& base : kBases) {
        for(const auto& turn : kTurns) {
            SCOPED_TRACE(turn.name);

            const Pose pose = poseAfterTurn(base, turn.q);

            EXPECT_TRUE(matrixNear(pose.toIsometry().linear(), turn.R, 1e-12));
            EXPECT_DOUBLE_EQ(pose.time, 2.0);
        }
    }
}


/** Successive relative motions multiply in order (turn about x, then about z is not turn about z, then x). */
TEST(IMU, update_pose_composes_in_order)
{
    // simple matrix transformation/multiplcation (in slam)

    // Absolute imu orientations: none, then 90 deg about x, then that followed by 90 deg about the new z.
    // (s, s, 0, 0) * (s, 0, 0, s) = (0.5, 0.5, -0.5, 0.5)
    const Eigen::Quaterniond o0 = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond o1(kS, kS, 0, 0);
    const Eigen::Quaterniond o2(0.5, 0.5, -0.5, 0.5);

    const Eigen::Matrix3d rx90 = mat3(1, 0, 0,  0, 0, -1,  0, 1, 0);
    const Eigen::Matrix3d rz90 = mat3(0, -1, 0,  1, 0, 0,  0, 0, 1);
    // rx90 * rz90 (the other order would give mat3(0, 0, 1,  1, 0, 0,  0, 1, 0))
    const Eigen::Matrix3d rx90_then_rz90 = mat3(0, -1, 0,  0, 0, -1,  1, 0, 0);

    SLAM slam;
    slam.update_pose_history(Pose{.time = 1.0, .q = o0}, Eigen::Vector3d::Zero());
    slam.update_pose_history(Pose{.time = 2.0, .q = o1}, Eigen::Vector3d::Zero());
    slam.update_pose_history(Pose{.time = 3.0, .q = o2}, Eigen::Vector3d::Zero());

    // Pose history: where we are after each reading
    ASSERT_EQ(slam.pose_history.size(), 3u);
    EXPECT_TRUE(matrixNear(slam.pose_history[0].toIsometry().linear(), Eigen::Matrix3d::Identity(), 1e-12));
    EXPECT_TRUE(matrixNear(slam.pose_history[1].toIsometry().linear(), rx90, 1e-12));
    EXPECT_TRUE(matrixNear(slam.pose_history[2].toIsometry().linear(), rx90_then_rz90, 1e-12));
    EXPECT_DOUBLE_EQ(slam.pose_history[0].time, 1.0);
    EXPECT_DOUBLE_EQ(slam.pose_history[1].time, 2.0);
    EXPECT_DOUBLE_EQ(slam.pose_history[2].time, 3.0);

    // Transform history: the relative motion between consecutive readings
    ASSERT_EQ(slam.transformation_history.size(), 3u);
    EXPECT_TRUE(matrixNear(slam.transformation_history[1].trans_mat.linear(), rx90, 1e-12));
    EXPECT_TRUE(matrixNear(slam.transformation_history[2].trans_mat.linear(), rz90, 1e-12));

    // The latest pose is the last entry of the history
    EXPECT_TRUE(matrixNear(slam.current_pose.toIsometry().linear(), rx90_then_rz90, 1e-12));
}


/** A small turn about x, y or z leaves the rotation matrix's diagonal close to 1. */
TEST(IMU, update_pose_small_rotation_diagonal_near_one)
{
    // check that the diagonal is wihtin +-0.05 of 1 for rotations around x,y,z

    const double angle = 10.0 * std::numbers::pi / 180.0;   // cos(10 deg) = 0.985

    for(int axis = 0; axis < 3; ++axis) {
        SCOPED_TRACE(axis);

        Eigen::Vector3d dir = Eigen::Vector3d::Zero();
        dir[axis] = 1.0;

        const Pose pose = poseAfterTurn(Eigen::Quaterniond::Identity(), Eigen::Quaterniond(Eigen::AngleAxisd(angle, dir)));
        const Eigen::Matrix3d R = pose.toIsometry().linear();

        for(int d = 0; d < 3; ++d) EXPECT_NEAR(R(d, d), 1.0, 0.05);

        // The entry on the turning axis does not move at all
        EXPECT_NEAR(R(axis, axis), 1.0, 1e-12);
    }
}


/** The trace of the rotation matrix is 1 + 2 cos(angle) for turns about an arbitrary axis, from any start. */
TEST(IMU, update_pose_trace_matches_angle)
{
    // check the trace with the angle calculated

    const Eigen::Vector3d axis = Eigen::Vector3d(1.0, 2.0, 2.0).normalized();   // (1, 2, 2) / 3

    for(double degrees : {30.0, 60.0, 120.0, 170.0}) {
        for(const auto& base : kBases) {
            SCOPED_TRACE(degrees);

            const double angle = degrees * std::numbers::pi / 180.0;
            const Pose pose = poseAfterTurn(base, Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis)));

            EXPECT_NEAR(pose.toIsometry().linear().trace(), 1.0 + 2.0 * std::cos(angle), 1e-12);
        }
    }
}


/** After many imu readings the rotation matrix is still a proper rotation: unit-length orthogonal columns, det 1. */
TEST(IMU, update_pose_columns_have_unit_length)
{
    // check that each column of the rotation matrix adds up to 1
    // (what a rotation matrix guarantees is that each column's squares add up to 1, and that the columns are
    //  perpendicular; the plain sum of a column is not 1 in general, e.g. -1 for a 90 deg turn about z)

    const Eigen::Vector3d axis = Eigen::Vector3d(1.0, -2.0, 2.0).normalized();
    const double step = 7.0 * std::numbers::pi / 180.0;

    SLAM slam;
    for(int idx = 0; idx <= 50; ++idx) {
        slam.update_pose_history(
            Pose{.time = idx * 0.01, .q = Eigen::Quaterniond(Eigen::AngleAxisd(idx * step, axis))},
            Eigen::Vector3d::Zero());
    }
    ASSERT_EQ(slam.pose_history.size(), 51u);

    for(const auto& pose : slam.pose_history) {
        const Eigen::Matrix3d R = pose.toIsometry().linear();

        for(int c = 0; c < 3; ++c) EXPECT_NEAR(R.col(c).squaredNorm(), 1.0, 1e-12);
        EXPECT_TRUE(matrixNear(R.transpose() * R, Eigen::Matrix3d::Identity(), 1e-12));
        EXPECT_NEAR(R.determinant(), 1.0, 1e-12);
    }
}


/**
 * TESTS TODO
 *
 * - isometry to quaternion and back                        -> isometry_quaternion_transform
 * - imu_reading_to_quaternion                              -> imu_reading_to_quaternion
 * - rotation matrix to quaternion                          -> rotation_matrix_to_quaternion
 * - simple matrix transformation/multiplcation (in slam)   -> update_pose_composes_in_order
 * - each column adds up to 1                               -> update_pose_columns_have_unit_length
 */
