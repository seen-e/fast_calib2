/*
 * Developer: Chunran Zheng <zhengcr@connect.hku.hk>
 * Library extraction: Seene Robotics, 2026-07-13
 *
 * This file is subject to the GNU General Public License version 2 in
 * the LICENSE file distributed with FAST-Calib2.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace fast_calib2
{

// The generic rigid transform always maps source points into the target frame:
// p_target = rotation_target_source * p_source + translation_target_source_m.
struct RigidTransformResult
{
  bool success{false};
  Eigen::Matrix3d rotation_target_source{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d translation_target_source_m{Eigen::Vector3d::Zero()};
  double rms_m{0.0};
  std::string failure_reason;
};

RigidTransformResult solveRigidTransformWeighted(
  const std::vector<Eigen::Vector3d> & source_points_m,
  const std::vector<Eigen::Vector3d> & target_points_m,
  const std::vector<double> * weights = nullptr);

struct CameraLidarScene
{
  std::uint32_t scene_id{0U};
  std::vector<Eigen::Vector3d> lidar_points_m;
  std::vector<Eigen::Vector3d> camera_points_m;
};

struct MultiSceneSolverOptions
{
  std::size_t minimum_scene_count{3U};
  std::size_t expected_points_per_scene{4U};
};

// This result is explicitly T_camera_lidar:
// p_camera = R_camera_lidar * p_lidar + t_camera_lidar.
struct CameraLidarTransformResult
{
  bool success{false};
  Eigen::Matrix3d rotation_camera_lidar{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d translation_camera_lidar_m{Eigen::Vector3d::Zero()};
  Eigen::Matrix4d transform_camera_lidar{Eigen::Matrix4d::Identity()};
  Eigen::Matrix3d rotation_lidar_camera{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d translation_lidar_camera_m{Eigen::Vector3d::Zero()};
  Eigen::Matrix4d transform_lidar_camera{Eigen::Matrix4d::Identity()};
  double rms_m{0.0};
  std::vector<double> per_scene_rms_m;
  std::vector<std::uint32_t> used_scene_ids;
  std::string equation{
    "p_camera = R_camera_lidar * p_lidar + t_camera_lidar"};
  std::string inverse_equation{
    "p_lidar = R_lidar_camera * p_camera + t_lidar_camera"};
  std::string failure_reason;
};

class MultiSceneCameraLidarSolver final
{
public:
  explicit MultiSceneCameraLidarSolver(MultiSceneSolverOptions options = {});

  bool addScene(const CameraLidarScene & scene, std::string & error);
  CameraLidarTransformResult solve() const;
  void reset();
  std::size_t sceneCount() const noexcept;

private:
  MultiSceneSolverOptions options_;
  std::vector<CameraLidarScene> scenes_;
};

}  // namespace fast_calib2
