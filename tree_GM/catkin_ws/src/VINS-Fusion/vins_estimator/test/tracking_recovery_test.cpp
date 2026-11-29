#include <gtest/gtest.h>
#include <ros/ros.h>
#include "../src/estimator/feature_manager.h"
#include "../src/estimator/tracking_health.h"
#include <limits>
#include "pnp_regression_data.h"

TEST(StereoPnP, RecoversPoseWithOutliers)
{
    Matrix3d rotations[WINDOW_SIZE + 1];
    FeatureManager manager(rotations);
    const Matrix3d expected_r = Eigen::AngleAxisd(0.06, Vector3d::UnitY()).toRotationMatrix();
    const Vector3d expected_p(0.05, -0.03, 0.02);
    vector<cv::Point3f> points;
    vector<cv::Point2f> pixels;
    for (int i = 0; i < 80; ++i)
    {
        Vector3d p((i % 10 - 4.5) * 0.25, (i / 10 - 3.5) * 0.2, 2 + (i % 7) * 0.3);
        points.emplace_back(p.x(), p.y(), p.z());
        Vector3d q = expected_r.transpose() * (p - expected_p);
        pixels.emplace_back(q.x() / q.z(), q.y() / q.z());
        if (i % 4 == 0)
            pixels.back() = cv::Point2f(0.8 + i * 0.01, -0.9);
    }
    Matrix3d r = Matrix3d::Identity();
    Vector3d p = Vector3d::Zero();
    ASSERT_TRUE(manager.solvePoseByPnP(r, p, pixels, points));
    EXPECT_LT((p - expected_p).norm(), 1e-4);
    EXPECT_LT((r - expected_r).norm(), 1e-4);
}

TEST(StereoPnP, RejectsInsufficientCorrespondencesWithoutChangingPose)
{
    Matrix3d rotations[WINDOW_SIZE + 1];
    FeatureManager manager(rotations);
    Matrix3d r = Matrix3d::Identity();
    Vector3d p(1, 2, 3);
    vector<cv::Point3f> points(8, cv::Point3f(0, 0, 3));
    vector<cv::Point2f> pixels(8, cv::Point2f(0, 0));
    EXPECT_FALSE(manager.solvePoseByPnP(r, p, pixels, points));
    EXPECT_EQ(p, Vector3d(1, 2, 3));
    pixels.resize(12);
    EXPECT_FALSE(manager.solvePoseByPnP(r, p, pixels, points));
}

TEST(StereoPnP, KeepsPlanarSceneOnThePreviousPoseBranch)
{
    Matrix3d rotations[WINDOW_SIZE + 1];
    FeatureManager manager(rotations);
    cv::RNG noise(17);
    for (int trial = 0; trial < 100; ++trial)
    {
        vector<cv::Point3f> points;
        vector<cv::Point2f> pixels;
        for (int i = 0; i < 80; ++i)
        {
            const float x = (i % 10 - 4.5) * 0.15;
            const float y = (i / 10 - 3.5) * 0.1;
            points.emplace_back(x, y, 3.0);
            pixels.emplace_back(x / 3.0 + noise.gaussian(0.0001),
                                y / 3.0 + noise.gaussian(0.0001));
            if (i % 5 == 0)
                pixels.back() = cv::Point2f(0.8 + i * 0.01, -0.9);
        }
        Matrix3d r = Matrix3d::Identity();
        Vector3d p = Vector3d::Zero();
        ASSERT_TRUE(manager.solvePoseByPnP(r, p, pixels, points));
        EXPECT_LT(p.norm(), 0.03);
        EXPECT_LT(Eigen::AngleAxisd(r).angle(), 0.02);
    }
}

TEST(TrackingMotion, AllowsHandheldMotion)
{
    EXPECT_TRUE(plausibleTrackingMotion(Vector3d(0.1, 0, 0), Matrix3d::Identity(),
                                       Vector3d::Zero(), Matrix3d::Identity(), 0.1));
}

TEST(StereoPnP, DoesNotFlipOnCapturedStaticCameraPoints)
{
    Matrix3d rotations[WINDOW_SIZE + 1];
    FeatureManager manager(rotations);
    Matrix3d r;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r(i, j) = pnp_previous_r[3 * i + j];
    Vector3d p(pnp_previous_p[0], pnp_previous_p[1], pnp_previous_p[2]);
    const Matrix3d previous_r = r;
    const Vector3d previous_p = p;
    vector<cv::Point3f> points;
    vector<cv::Point2f> pixels;
    for (const auto &row : pnp_regression_points)
    {
        points.emplace_back(row[0], row[1], row[2]);
        pixels.emplace_back(row[3], row[4]);
    }
    ASSERT_TRUE(manager.solvePoseByPnP(r, p, pixels, points));
    EXPECT_LT((p - previous_p).norm(), 0.02);
    EXPECT_LT(Eigen::AngleAxisd(previous_r.transpose() * r).angle(), 0.02);
}

TEST(TrackingMotion, RejectsRecordedEightMetreJumpAndInvalidPose)
{
    const Matrix3d r = Matrix3d::Identity();
    EXPECT_FALSE(plausibleTrackingMotion(Vector3d(5.22, 3.94, 5.32), r, Vector3d::Zero(), r, 0.1));
    EXPECT_FALSE(plausibleTrackingMotion(Vector3d(std::numeric_limits<double>::quiet_NaN(), 0, 0), r,
                                        Vector3d::Zero(), r, 0.1));
    EXPECT_FALSE(plausibleTrackingMotion(Vector3d::Zero(), r, Vector3d::Zero(), r, 0.6));
    EXPECT_FALSE(plausibleTrackingMotion(Vector3d::Zero(), r, Vector3d::Zero(), r, 0));
    EXPECT_FALSE(plausibleTrackingMotion(Vector3d::Zero(), Eigen::AngleAxisd(1.5, Vector3d::UnitY()).toRotationMatrix(),
                                        Vector3d::Zero(), r, 0.1));
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "tracking_recovery_test", ros::init_options::AnonymousName);
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
