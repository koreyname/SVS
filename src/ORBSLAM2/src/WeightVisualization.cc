#include "WeightVisualization.h"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace ORB_SLAM2
{

cv::Mat DrawWeightMask(const cv::Size &size,
                       const std::vector<cv::KeyPoint> &keypoints,
                       const std::vector<float> &weights,
                       int supportRadius, float safeThreshold)
{
    if(size.width <= 0 || size.height <= 0)
        return cv::Mat();

    cv::Mat image(size, CV_8UC3, cv::Scalar(0, 255, 0));
    cv::Mat seeds(size, CV_8U, cv::Scalar(255));
    std::vector<cv::Point> positions;
    std::vector<float> validWeights;
    const size_t count = std::min(keypoints.size(), weights.size());
    positions.reserve(count);
    validWeights.reserve(count);
    for(size_t i=0; i<count; ++i)
    {
        const cv::Point2f &point = keypoints[i].pt;
        if(!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(weights[i]))
            continue;
        // Match the feature-point view's rounding at image boundaries.
        if(point.x < -1.f || point.y < -1.f || point.x > size.width || point.y > size.height)
            continue;
        const cv::Point pixel(cvRound(point.x), cvRound(point.y));
        if(pixel.x < 0 || pixel.y < 0 || pixel.x >= size.width || pixel.y >= size.height)
            continue;
        positions.push_back(pixel);
        validWeights.push_back(std::min(std::max(weights[i], 0.f), 1.f));
        seeds.at<uchar>(pixel) = 0;
    }
    if(positions.empty())
        return image;

    cv::Mat distances, labels;
    cv::distanceTransform(seeds, distances, labels, cv::DIST_L2,
                          cv::DIST_MASK_5, cv::DIST_LABEL_PIXEL);
    // DIST_LABEL_PIXEL assigns a distinct positive label to each zero seed.
    std::vector<float> labelWeights(positions.size()+1, 1.f);
    std::vector<cv::Point> labelPositions(positions.size()+1);
    for(size_t i=0; i<positions.size(); ++i)
    {
        const int label = labels.at<int>(positions[i]);
        labelWeights[label] = std::min(labelWeights[label], validWeights[i]);
        labelPositions[label] = positions[i];
    }

    const double radius = std::max(1, supportRadius);
    const double radiusSquared = radius * radius;
    for(int y=0; y<size.height; ++y)
    {
        const int* row = labels.ptr<int>(y);
        cv::Vec3b* out = image.ptr<cv::Vec3b>(y);
        for(int x=0; x<size.width; ++x)
        {
            const int label = row[x];
            if(label <= 0 || static_cast<size_t>(label) >= labelWeights.size())
                continue;
            const cv::Point &point = labelPositions[label];
            const double dx = x - point.x;
            const double dy = y - point.y;
            if(dx*dx + dy*dy > radiusSquared)
                continue;
            out[x] = labelWeights[label] > safeThreshold ?
                cv::Vec3b(0, 255, 0) : cv::Vec3b(0, 0, 255);
        }
    }
    return image;
}

} // namespace ORB_SLAM2
