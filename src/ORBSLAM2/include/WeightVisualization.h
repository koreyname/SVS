#ifndef ORB_SLAM2_WEIGHT_VISUALIZATION_H
#define ORB_SLAM2_WEIGHT_VISUALIZATION_H

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <vector>

namespace ORB_SLAM2
{

// Project final feature weights into a bounded nearest-feature region map.
// Green: weight > threshold or no support; red: supported weight <= threshold.
// Features at the same raster pixel use the lowest weight.
cv::Mat DrawWeightMask(const cv::Size &size,
                       const std::vector<cv::KeyPoint> &keypoints,
                       const std::vector<float> &weights,
                       int supportRadius, float safeThreshold);

} // namespace ORB_SLAM2

#endif
