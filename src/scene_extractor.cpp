/*
 * This file is part of FAST-Calib2 and is distributed under GPLv2.
 */
#include "fast_calib2/scene_extractor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/logger.hpp>

#include "common_lib.h"
#include "lidar_detect.hpp"
#include "qr_detect.hpp"

namespace fast_calib2
{
namespace
{

bool finitePositive(const double value)
{
  return std::isfinite(value) && value > 0.0;
}

std::string validateConfig(const SceneExtractorConfig& config)
{
  if (!finitePositive(config.camera.fx) || !finitePositive(config.camera.fy)) {
    return "camera focal lengths must be finite and positive";
  }
  if (!std::isfinite(config.camera.cx) || !std::isfinite(config.camera.cy)) {
    return "camera principal point must be finite";
  }
  if (!finitePositive(config.camera.marker_size_m) ||
    !finitePositive(config.camera.marker_center_width_m) ||
    !finitePositive(config.camera.marker_center_height_m))
  {
    return "camera target dimensions must be finite and positive";
  }
  if (config.camera.minimum_detected_markers < 1 ||
    config.camera.minimum_detected_markers > 4)
  {
    return "minimum_detected_markers must be in [1, 4]";
  }
  if (!finitePositive(config.board.hole_center_width_m) ||
    !finitePositive(config.board.hole_center_height_m) ||
    !finitePositive(config.board.hole_radius_m) ||
    !finitePositive(config.board.annulus_half_width_m) ||
    !finitePositive(config.board.board_width_m) ||
    !finitePositive(config.board.board_height_m) ||
    !finitePositive(config.board.maximum_geometry_error_m))
  {
    return "calibration board dimensions and tolerance must be finite and positive";
  }
  if (!(config.lidar.x_min_m < config.lidar.x_max_m) ||
    !(config.lidar.y_min_m < config.lidar.y_max_m) ||
    !(config.lidar.z_min_m < config.lidar.z_max_m))
  {
    return "LiDAR ROI minimums must be smaller than maximums";
  }
  if (!finitePositive(config.lidar.board_roi_margin_m) ||
    !finitePositive(config.lidar.board_roi_depth_m) ||
    !finitePositive(config.lidar.auto_roi_voxel_leaf_m) ||
    !finitePositive(config.lidar.annulus_voxel_leaf_m))
  {
    return "LiDAR board ROI and voxel dimensions must be finite and positive";
  }
  return {};
}

Params toLegacyParams(const SceneExtractorConfig& config)
{
  Params params{};
  params.x_min = config.lidar.x_min_m;
  params.x_max = config.lidar.x_max_m;
  params.y_min = config.lidar.y_min_m;
  params.y_max = config.lidar.y_max_m;
  params.z_min = config.lidar.z_min_m;
  params.z_max = config.lidar.z_max_m;
  params.use_auto_lidar_roi = config.lidar.use_auto_roi;
  params.fx = config.camera.fx;
  params.fy = config.camera.fy;
  params.cx = config.camera.cx;
  params.cy = config.camera.cy;
  params.k1 = config.camera.k1;
  params.k2 = config.camera.k2;
  params.p1 = config.camera.p1;
  params.p2 = config.camera.p2;
  params.marker_size = config.camera.marker_size_m;
  params.delta_width_qr_center = config.camera.marker_center_width_m;
  params.delta_height_qr_center = config.camera.marker_center_height_m;
  params.delta_width_circles = config.board.hole_center_width_m;
  params.delta_height_circles = config.board.hole_center_height_m;
  params.circle_radius = config.board.hole_radius_m;
  params.annulus_half_width = config.board.annulus_half_width_m;
  params.board_width = config.board.board_width_m;
  params.board_height = config.board.board_height_m;
  params.board_roi_margin = config.lidar.board_roi_margin_m;
  params.board_roi_depth = config.lidar.board_roi_depth_m;
  params.auto_roi_voxel_leaf = config.lidar.auto_roi_voxel_leaf_m;
  params.annulus_voxel_leaf = config.lidar.annulus_voxel_leaf_m;
  params.min_detected_markers = config.camera.minimum_detected_markers;
  params.lidar_flip_yz = config.lidar.flip_yz_for_ordering;
  return params;
}

double geometryMaxError(
  const pcl::PointCloud<pcl::PointXYZ>& centers,
  const CalibrationBoardConfig& board)
{
  if (centers.size() != 4U) {
    return std::numeric_limits<double>::infinity();
  }
  std::vector<double> measured;
  measured.reserve(6U);
  for (std::size_t first = 0; first < centers.size(); ++first) {
    for (std::size_t second = first + 1U; second < centers.size(); ++second) {
      measured.push_back(distance3D(centers[first], centers[second]));
    }
  }
  std::sort(measured.begin(), measured.end());
  const double diagonal = std::hypot(board.hole_center_width_m, board.hole_center_height_m);
  std::array<double, 6> expected{
    board.hole_center_height_m, board.hole_center_height_m,
    board.hole_center_width_m, board.hole_center_width_m, diagonal, diagonal};
  std::sort(expected.begin(), expected.end());
  double maximum = 0.0;
  for (std::size_t index = 0; index < expected.size(); ++index) {
    maximum = std::max(maximum, std::abs(measured[index] - expected[index]));
  }
  return maximum;
}

void copyCenters(
  const pcl::PointCloud<pcl::PointXYZ>& source,
  std::array<Eigen::Vector3d, 4>& destination)
{
  for (std::size_t index = 0; index < destination.size(); ++index) {
    const auto& point = source[index];
    destination[index] = Eigen::Vector3d(point.x, point.y, point.z);
  }
}

SceneExtractionResult failure(
  const SceneExtractionError error, std::string message, cv::Mat annotated = {})
{
  SceneExtractionResult result;
  result.error = error;
  result.message = std::move(message);
  result.annotated_image = std::move(annotated);
  return result;
}

}  // namespace

SceneExtractionResult extractSceneCorrespondences(
  const cv::Mat& image,
  const std::vector<PointXYZIR>& point_cloud,
  const SceneExtractorConfig& config)
{
  if (image.empty() || image.cols <= 0 || image.rows <= 0) {
    return failure(SceneExtractionError::kInvalidImage, "input image is empty");
  }
  if (point_cloud.empty()) {
    return failure(SceneExtractionError::kInvalidPointCloud, "input LiDAR point cloud is empty");
  }
  const bool has_finite_point = std::any_of(
    point_cloud.begin(), point_cloud.end(), [](const PointXYZIR& point) {
      return std::isfinite(point.x) && std::isfinite(point.y) &&
             std::isfinite(point.z) && std::isfinite(point.intensity);
    });
  if (!has_finite_point) {
    return failure(
      SceneExtractionError::kInvalidPointCloud,
      "input LiDAR point cloud contains no finite XYZ/intensity samples");
  }
  const std::string config_error = validateConfig(config);
  if (!config_error.empty()) {
    return failure(SceneExtractionError::kInvalidConfiguration, config_error);
  }

  try {
    Params params = toLegacyParams(config);
    const rclcpp::Logger logger = rclcpp::get_logger("fast_calib2.scene_extractor");
    QRDetect qr_detector(logger, params);
    LidarDetect lidar_detector(logger, params);

    cv::Mat working_image = image.clone();
    pcl::PointCloud<pcl::PointXYZ>::Ptr camera_raw(new pcl::PointCloud<pcl::PointXYZ>);
    qr_detector.detect_qr(working_image, camera_raw);
    if (camera_raw->size() != 4U) {
      return failure(
        SceneExtractionError::kCameraTargetNotFound,
        "ArUco board detection did not produce exactly four camera-frame hole centers",
        qr_detector.imageCopy_.clone());
    }

    pcl::PointCloud<Common::Point>::Ptr lidar_input(new pcl::PointCloud<Common::Point>);
    lidar_input->reserve(point_cloud.size());
    for (const auto& input : point_cloud) {
      if (!std::isfinite(input.x) || !std::isfinite(input.y) ||
        !std::isfinite(input.z) || !std::isfinite(input.intensity))
      {
        continue;
      }
      Common::Point output;
      output.x = input.x;
      output.y = input.y;
      output.z = input.z;
      output.intensity = input.intensity;
      output.ring = input.ring;
      lidar_input->push_back(output);
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr lidar_raw(new pcl::PointCloud<pcl::PointXYZ>);
    if (config.lidar.kind == LidarKind::kMechanical) {
      lidar_detector.detect_mech_lidar(lidar_input, lidar_raw);
    } else {
      lidar_detector.detect_solid_lidar(lidar_input, lidar_raw);
    }
    if (lidar_raw->size() != 4U) {
      return failure(
        SceneExtractionError::kLidarTargetNotFound,
        "annulus detection did not produce exactly four LiDAR-frame hole centers",
        qr_detector.imageCopy_.clone());
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr camera_sorted(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr lidar_sorted(new pcl::PointCloud<pcl::PointXYZ>);
    sortPatternCenters(camera_raw, camera_sorted, "camera");
    sortPatternCenters(lidar_raw, lidar_sorted, "lidar", config.lidar.flip_yz_for_ordering);

    SceneExtractionResult result;
    result.annotated_image = qr_detector.imageCopy_.clone();
    result.camera_geometry_max_error_m = geometryMaxError(*camera_sorted, config.board);
    result.lidar_geometry_max_error_m = geometryMaxError(*lidar_sorted, config.board);
    if (result.camera_geometry_max_error_m > config.board.maximum_geometry_error_m) {
      result.error = SceneExtractionError::kCameraGeometryInvalid;
      result.message = "camera hole centers fail calibration-board geometry tolerance";
      return result;
    }
    if (result.lidar_geometry_max_error_m > config.board.maximum_geometry_error_m) {
      result.error = SceneExtractionError::kLidarGeometryInvalid;
      result.message = "LiDAR hole centers fail calibration-board geometry tolerance";
      return result;
    }

    copyCenters(*camera_sorted, result.camera_hole_centers_m);
    copyCenters(*lidar_sorted, result.lidar_hole_centers_m);
    for (std::size_t index = 0U; index < result.camera_hole_pixels.size(); ++index) {
      const auto& point = (*camera_sorted)[index];
      const cv::Point2f pixel = qr_detector.projectPointDist(
        cv::Point3f(point.x, point.y, point.z),
        qr_detector.cameraMatrix_, qr_detector.distCoeffs_);
      result.camera_hole_pixels[index] = cv::Point2d(pixel.x, pixel.y);
    }
    result.success = true;
    result.error = SceneExtractionError::kNone;
    result.message = "four ordered camera/LiDAR hole-center correspondences extracted";
    return result;
  } catch (const cv::Exception& exception) {
    return failure(
      SceneExtractionError::kProcessingFailure,
      std::string("OpenCV scene extraction failure: ") + exception.what());
  } catch (const std::exception& exception) {
    return failure(
      SceneExtractionError::kProcessingFailure,
      std::string("scene extraction failure: ") + exception.what());
  } catch (...) {
    return failure(SceneExtractionError::kProcessingFailure, "unknown scene extraction failure");
  }
}

}  // namespace fast_calib2
