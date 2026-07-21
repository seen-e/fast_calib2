/*
 * Copyright 2026 Seene Robotics
 *
 * This file is subject to the GNU General Public License version 2 in
 * the LICENSE file distributed with FAST-Calib2.
 */

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

#include "fast_calib2/multi_scene_solver.hpp"

namespace fast_calib2
{
namespace
{

const std::vector<Eigen::Vector3d> kLidarPoints{
  Eigen::Vector3d(-0.2, -0.1, 1.0),
  Eigen::Vector3d(0.2, -0.1, 1.0),
  Eigen::Vector3d(0.2, 0.1, 1.0),
  Eigen::Vector3d(-0.2, 0.1, 1.0)};

CameraLidarScene makeScene(
  std::uint32_t scene_id,
  const Eigen::Matrix3d & rotation_camera_lidar,
  const Eigen::Vector3d & translation_camera_lidar,
  const Eigen::Vector3d & scene_offset)
{
  CameraLidarScene scene;
  scene.scene_id = scene_id;
  for (const auto & base_point : kLidarPoints) {
    const Eigen::Vector3d lidar_point = base_point + scene_offset;
    scene.lidar_points_m.push_back(lidar_point);
    scene.camera_points_m.push_back(
      rotation_camera_lidar * lidar_point + translation_camera_lidar);
  }
  return scene;
}

TEST(RigidTransformSolverTest, PreservesWeightedSourceToTargetEquation)
{
  const Eigen::Matrix3d rotation =
    Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d translation(0.3, -0.1, 0.2);
  std::vector<Eigen::Vector3d> source{
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 1.0, 0.0), Eigen::Vector3d(0.0, 0.0, 1.0)};
  std::vector<Eigen::Vector3d> target;
  for (const auto & point : source) {
    target.push_back(rotation * point + translation);
  }
  const std::vector<double> weights{1.0, 2.0, 3.0, 4.0};

  const RigidTransformResult result =
    solveRigidTransformWeighted(source, target, &weights);

  ASSERT_TRUE(result.success) << result.failure_reason;
  EXPECT_TRUE(result.rotation_target_source.isApprox(rotation, 1.0e-12));
  EXPECT_TRUE(result.translation_target_source_m.isApprox(translation, 1.0e-12));
  EXPECT_NEAR(result.rms_m, 0.0, 1.0e-12);
}

TEST(RigidTransformSolverTest, RejectsInvalidWeightsAndDegenerateGeometry)
{
  const std::vector<Eigen::Vector3d> collinear{
    Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), 2.0 * Eigen::Vector3d::UnitX()};
  const RigidTransformResult degenerate =
    solveRigidTransformWeighted(collinear, collinear);
  EXPECT_FALSE(degenerate.success);
  EXPECT_NE(degenerate.failure_reason.find("degenerate"), std::string::npos);

  const std::vector<double> invalid_weights{
    1.0, std::numeric_limits<double>::quiet_NaN(), 1.0};
  const RigidTransformResult invalid =
    solveRigidTransformWeighted(collinear, collinear, &invalid_weights);
  EXPECT_FALSE(invalid.success);
  EXPECT_NE(invalid.failure_reason.find("weights"), std::string::npos);
}

TEST(MultiSceneSolverTest, RecoversExplicitCameraFromLidarAndInverse)
{
  const Eigen::Matrix3d rotation =
    Eigen::AngleAxisd(-0.15, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d translation(0.12, -0.03, 0.08);
  MultiSceneCameraLidarSolver solver;
  std::string error;
  ASSERT_TRUE(solver.addScene(
      makeScene(10U, rotation, translation, Eigen::Vector3d::Zero()), error)) << error;
  ASSERT_TRUE(solver.addScene(
      makeScene(11U, rotation, translation, Eigen::Vector3d(0.1, 0.0, 0.2)), error)) << error;
  ASSERT_TRUE(solver.addScene(
      makeScene(12U, rotation, translation, Eigen::Vector3d(-0.1, 0.05, 0.4)), error)) << error;

  const CameraLidarTransformResult result = solver.solve();

  ASSERT_TRUE(result.success) << result.failure_reason;
  EXPECT_TRUE(result.rotation_camera_lidar.isApprox(rotation, 1.0e-12));
  EXPECT_TRUE(result.translation_camera_lidar_m.isApprox(translation, 1.0e-12));
  EXPECT_TRUE((result.transform_lidar_camera * result.transform_camera_lidar)
    .isApprox(Eigen::Matrix4d::Identity(), 1.0e-12));
  EXPECT_NEAR(result.rms_m, 0.0, 1.0e-12);
  ASSERT_EQ(result.per_scene_rms_m.size(), 3U);
  EXPECT_EQ(result.used_scene_ids, (std::vector<std::uint32_t>{10U, 11U, 12U}));
  EXPECT_NE(result.equation.find("p_camera"), std::string::npos);
}

TEST(MultiSceneSolverTest, EnforcesSceneShapeCountAndIdentity)
{
  MultiSceneCameraLidarSolver solver;
  const Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  std::string error;
  CameraLidarScene malformed = makeScene(
    1U, rotation, translation, Eigen::Vector3d::Zero());
  malformed.camera_points_m.pop_back();
  EXPECT_FALSE(solver.addScene(malformed, error));
  EXPECT_NE(error.find("counts differ"), std::string::npos);

  ASSERT_TRUE(solver.addScene(
      makeScene(1U, rotation, translation, Eigen::Vector3d::Zero()), error));
  EXPECT_FALSE(solver.addScene(
      makeScene(1U, rotation, translation, Eigen::Vector3d::UnitZ()), error));
  EXPECT_NE(error.find("already"), std::string::npos);
  EXPECT_FALSE(solver.solve().success);
  solver.reset();
  EXPECT_EQ(solver.sceneCount(), 0U);
}

}  // namespace
}  // namespace fast_calib2
