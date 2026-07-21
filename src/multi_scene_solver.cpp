/*
 * Developer: Chunran Zheng <zhengcr@connect.hku.hk>
 * Library extraction: Seene Robotics, 2026-07-13
 *
 * The weighted SVD and reflection correction preserve the mathematics from
 * the original src/multi_scene.cpp implementation. This file is subject to
 * the GNU General Public License version 2 in the package LICENSE file.
 */

#include "fast_calib2/multi_scene_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include <Eigen/SVD>
#include <Eigen/LU>

namespace fast_calib2
{
namespace
{

bool finitePoints(const std::vector<Eigen::Vector3d> & points)
{
  return std::all_of(
    points.begin(), points.end(),
    [](const Eigen::Vector3d & point) {return point.allFinite();});
}

std::string validateScene(
  const CameraLidarScene & scene, const MultiSceneSolverOptions & options)
{
  if (scene.lidar_points_m.size() != scene.camera_points_m.size()) {
    return "LiDAR and camera point counts differ";
  }
  if (scene.lidar_points_m.size() != options.expected_points_per_scene) {
    return "scene point count does not match expected_points_per_scene";
  }
  if (!finitePoints(scene.lidar_points_m) || !finitePoints(scene.camera_points_m)) {
    return "scene contains non-finite point coordinates";
  }
  return {};
}

}  // namespace

RigidTransformResult solveRigidTransformWeighted(
  const std::vector<Eigen::Vector3d> & source_points_m,
  const std::vector<Eigen::Vector3d> & target_points_m,
  const std::vector<double> * weights)
{
  RigidTransformResult result;
  const std::size_t point_count = source_points_m.size();
  if (point_count < 3U || target_points_m.size() != point_count) {
    result.failure_reason = "at least three paired source and target points are required";
    return result;
  }
  if (!finitePoints(source_points_m) || !finitePoints(target_points_m)) {
    result.failure_reason = "point coordinates must be finite";
    return result;
  }

  std::vector<double> effective_weights(point_count, 1.0);
  if (weights != nullptr) {
    if (weights->size() != point_count) {
      result.failure_reason = "weight count does not match point count";
      return result;
    }
    effective_weights = *weights;
  }
  double weight_sum = 0.0;
  for (const double weight : effective_weights) {
    if (!std::isfinite(weight) || weight < 0.0) {
      result.failure_reason = "weights must be finite and non-negative";
      return result;
    }
    weight_sum += weight;
  }
  if (!std::isfinite(weight_sum) ||
    weight_sum <= std::numeric_limits<double>::epsilon())
  {
    result.failure_reason = "sum of weights must be positive and finite";
    return result;
  }

  Eigen::Vector3d source_centroid = Eigen::Vector3d::Zero();
  Eigen::Vector3d target_centroid = Eigen::Vector3d::Zero();
  for (std::size_t index = 0U; index < point_count; ++index) {
    source_centroid += effective_weights[index] * source_points_m[index];
    target_centroid += effective_weights[index] * target_points_m[index];
  }
  source_centroid /= weight_sum;
  target_centroid /= weight_sum;

  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (std::size_t index = 0U; index < point_count; ++index) {
    const Eigen::Vector3d source_offset = source_points_m[index] - source_centroid;
    const Eigen::Vector3d target_offset = target_points_m[index] - target_centroid;
    covariance += effective_weights[index] * source_offset * target_offset.transpose();
  }

  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(
    covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Vector3d singular_values = svd.singularValues();
  if (!singular_values.allFinite() ||
    singular_values[1] <= std::numeric_limits<double>::epsilon() *
    std::max(1.0, singular_values[0]))
  {
    result.failure_reason = "point geometry is degenerate or collinear";
    return result;
  }
  const Eigen::Matrix3d u = svd.matrixU();
  const Eigen::Matrix3d v = svd.matrixV();
  Eigen::Matrix3d rotation = v * u.transpose();
  if (rotation.determinant() < 0.0) {
    Eigen::Matrix3d reflection_correction = Eigen::Matrix3d::Identity();
    reflection_correction(2, 2) = -1.0;
    rotation = v * reflection_correction * u.transpose();
  }
  const Eigen::Vector3d translation = target_centroid - rotation * source_centroid;

  double weighted_squared_error = 0.0;
  for (std::size_t index = 0U; index < point_count; ++index) {
    const Eigen::Vector3d residual =
      rotation * source_points_m[index] + translation - target_points_m[index];
    weighted_squared_error += effective_weights[index] * residual.squaredNorm();
  }
  result.rotation_target_source = rotation;
  result.translation_target_source_m = translation;
  result.rms_m = std::sqrt(weighted_squared_error / weight_sum);
  result.success = rotation.allFinite() && translation.allFinite() &&
    std::isfinite(result.rms_m);
  if (!result.success) {
    result.failure_reason = "weighted SVD produced non-finite output";
  }
  return result;
}

MultiSceneCameraLidarSolver::MultiSceneCameraLidarSolver(MultiSceneSolverOptions options)
: options_(std::move(options))
{
}

bool MultiSceneCameraLidarSolver::addScene(
  const CameraLidarScene & scene, std::string & error)
{
  if (options_.minimum_scene_count == 0U || options_.expected_points_per_scene < 3U) {
    error = "solver options require a positive scene count and at least three points per scene";
    return false;
  }
  error = validateScene(scene, options_);
  if (!error.empty()) {
    return false;
  }
  if (std::any_of(
      scenes_.begin(), scenes_.end(),
      [&scene](const CameraLidarScene & existing) {
        return existing.scene_id == scene.scene_id;
      }))
  {
    error = "scene identifier has already been added";
    return false;
  }
  scenes_.push_back(scene);
  return true;
}

CameraLidarTransformResult MultiSceneCameraLidarSolver::solve() const
{
  CameraLidarTransformResult result;
  if (options_.minimum_scene_count == 0U || options_.expected_points_per_scene < 3U) {
    result.failure_reason =
      "solver options require a positive scene count and at least three points per scene";
    return result;
  }
  if (scenes_.size() < options_.minimum_scene_count) {
    result.failure_reason = "too few camera-LiDAR scenes";
    return result;
  }

  std::vector<Eigen::Vector3d> lidar_points;
  std::vector<Eigen::Vector3d> camera_points;
  lidar_points.reserve(scenes_.size() * options_.expected_points_per_scene);
  camera_points.reserve(scenes_.size() * options_.expected_points_per_scene);
  for (const auto & scene : scenes_) {
    const std::string scene_error = validateScene(scene, options_);
    if (!scene_error.empty()) {
      result.failure_reason = "stored scene is invalid: " + scene_error;
      return result;
    }
    lidar_points.insert(
      lidar_points.end(), scene.lidar_points_m.begin(), scene.lidar_points_m.end());
    camera_points.insert(
      camera_points.end(), scene.camera_points_m.begin(), scene.camera_points_m.end());
    result.used_scene_ids.push_back(scene.scene_id);
  }

  const RigidTransformResult rigid =
    solveRigidTransformWeighted(lidar_points, camera_points, nullptr);
  if (!rigid.success) {
    result.failure_reason = rigid.failure_reason;
    return result;
  }
  result.rotation_camera_lidar = rigid.rotation_target_source;
  result.translation_camera_lidar_m = rigid.translation_target_source_m;
  result.transform_camera_lidar.block<3, 3>(0, 0) = result.rotation_camera_lidar;
  result.transform_camera_lidar.block<3, 1>(0, 3) = result.translation_camera_lidar_m;
  result.rotation_lidar_camera = result.rotation_camera_lidar.transpose();
  result.translation_lidar_camera_m =
    -result.rotation_lidar_camera * result.translation_camera_lidar_m;
  result.transform_lidar_camera.block<3, 3>(0, 0) = result.rotation_lidar_camera;
  result.transform_lidar_camera.block<3, 1>(0, 3) = result.translation_lidar_camera_m;
  result.rms_m = rigid.rms_m;

  result.per_scene_rms_m.reserve(scenes_.size());
  for (const auto & scene : scenes_) {
    double squared_error = 0.0;
    for (std::size_t index = 0U; index < scene.lidar_points_m.size(); ++index) {
      const Eigen::Vector3d residual = result.rotation_camera_lidar *
        scene.lidar_points_m[index] + result.translation_camera_lidar_m -
        scene.camera_points_m[index];
      squared_error += residual.squaredNorm();
    }
    result.per_scene_rms_m.push_back(std::sqrt(
      squared_error / static_cast<double>(scene.lidar_points_m.size())));
  }
  result.success = true;
  return result;
}

void MultiSceneCameraLidarSolver::reset()
{
  scenes_.clear();
}

std::size_t MultiSceneCameraLidarSolver::sceneCount() const noexcept
{
  return scenes_.size();
}

}  // namespace fast_calib2
