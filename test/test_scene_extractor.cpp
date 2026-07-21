#include <limits>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include "fast_calib2/scene_extractor.hpp"

namespace fast_calib2
{
namespace
{

SceneExtractorConfig validConfig()
{
  SceneExtractorConfig config;
  config.camera.fx = 800.0;
  config.camera.fy = 800.0;
  config.camera.cx = 320.0;
  config.camera.cy = 240.0;
  return config;
}

std::vector<PointXYZIR> onePointCloud()
{
  return {{1.0F, 0.0F, 0.0F, 100.0F, 0U}};
}

TEST(SceneExtractor, RejectsEmptyImageBeforeDetection)
{
  const auto result = extractSceneCorrespondences(cv::Mat{}, onePointCloud(), validConfig());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, SceneExtractionError::kInvalidImage);
  EXPECT_FALSE(result.message.empty());
}

TEST(SceneExtractor, RejectsEmptyCloudBeforeDetection)
{
  const cv::Mat image(8, 8, CV_8UC3, cv::Scalar::all(0));
  const auto result = extractSceneCorrespondences(image, {}, validConfig());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, SceneExtractionError::kInvalidPointCloud);
}

TEST(SceneExtractor, RejectsInvalidConfiguration)
{
  const cv::Mat image(8, 8, CV_8UC3, cv::Scalar::all(0));
  auto config = validConfig();
  config.board.hole_radius_m = std::numeric_limits<double>::quiet_NaN();
  const auto result = extractSceneCorrespondences(image, onePointCloud(), config);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, SceneExtractionError::kInvalidConfiguration);
  EXPECT_NE(result.message.find("board"), std::string::npos);
}

TEST(SceneExtractor, ReportsCameraDetectionFailureWithoutFixture)
{
  const cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(0));
  const auto result = extractSceneCorrespondences(image, onePointCloud(), validConfig());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, SceneExtractionError::kCameraTargetNotFound);
  EXPECT_FALSE(result.annotated_image.empty());
}

TEST(SceneExtractor, RejectsCloudWhenAllMeasurementsAreNonFinite)
{
  const cv::Mat image(8, 8, CV_8UC3, cv::Scalar::all(0));
  const std::vector<PointXYZIR> cloud{{
    std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F, 1.0F, 0U}};
  const auto result = extractSceneCorrespondences(image, cloud, validConfig());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, SceneExtractionError::kInvalidPointCloud);
}

}  // namespace
}  // namespace fast_calib2
