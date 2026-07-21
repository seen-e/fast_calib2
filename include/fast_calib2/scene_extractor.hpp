/*
 * This file is part of FAST-Calib2 and is distributed under GPLv2.
 */
#ifndef FAST_CALIB2__SCENE_EXTRACTOR_HPP_
#define FAST_CALIB2__SCENE_EXTRACTOR_HPP_

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>

namespace fast_calib2
{

enum class LidarKind
{
  kSolidState,
  kMechanical,
};

enum class SceneExtractionError
{
  kNone,
  kInvalidImage,
  kInvalidPointCloud,
  kInvalidConfiguration,
  kCameraTargetNotFound,
  kLidarTargetNotFound,
  kCameraGeometryInvalid,
  kLidarGeometryInvalid,
  kProcessingFailure,
};

struct PointXYZIR
{
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
  float intensity{0.0F};
  std::uint16_t ring{0U};
};

struct CameraTargetConfig
{
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
  double k1{0.0};
  double k2{0.0};
  double p1{0.0};
  double p2{0.0};
  double marker_size_m{0.2};
  double marker_center_width_m{0.55};
  double marker_center_height_m{0.35};
  int minimum_detected_markers{3};
};

struct CalibrationBoardConfig
{
  double hole_center_width_m{0.5};
  double hole_center_height_m{0.4};
  double hole_radius_m{0.12};
  double annulus_half_width_m{0.025};
  double board_width_m{1.4};
  double board_height_m{1.0};
  double maximum_geometry_error_m{0.08};
};

struct LidarTargetConfig
{
  LidarKind kind{LidarKind::kSolidState};
  bool use_auto_roi{false};
  double x_min_m{1.5};
  double x_max_m{3.0};
  double y_min_m{-1.5};
  double y_max_m{2.0};
  double z_min_m{-0.5};
  double z_max_m{2.0};
  double board_roi_margin_m{0.08};
  double board_roi_depth_m{0.12};
  double auto_roi_voxel_leaf_m{0.01};
  double annulus_voxel_leaf_m{0.005};
  bool flip_yz_for_ordering{false};
};

struct SceneExtractorConfig
{
  CameraTargetConfig camera;
  CalibrationBoardConfig board;
  LidarTargetConfig lidar;
};

struct SceneExtractionResult
{
  bool success{false};
  SceneExtractionError error{SceneExtractionError::kNone};
  std::string message;
  std::string camera_frame_semantics{"optical frame: +x right, +y down, +z forward"};
  std::string lidar_frame_semantics{"input LiDAR sensor frame; no transform applied"};
  std::array<Eigen::Vector3d, 4> camera_hole_centers_m{};
  std::array<Eigen::Vector3d, 4> lidar_hole_centers_m{};
  std::array<cv::Point2d, 4> camera_hole_pixels{};
  double camera_geometry_max_error_m{0.0};
  double lidar_geometry_max_error_m{0.0};
  cv::Mat annotated_image;
};

// Runs the original ArUco-board pose and LiDAR annulus-center algorithms in memory.
// The two arrays share the same deterministic target-hole ordering.
SceneExtractionResult extractSceneCorrespondences(
  const cv::Mat& image,
  const std::vector<PointXYZIR>& point_cloud,
  const SceneExtractorConfig& config);

}  // namespace fast_calib2

#endif  // FAST_CALIB2__SCENE_EXTRACTOR_HPP_
