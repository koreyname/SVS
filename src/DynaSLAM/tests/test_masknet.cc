#include "MaskNet.h"
#include <opencv2/imgcodecs.hpp>
#include <unistd.h>
#include <iostream>
#include <stdexcept>

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

int main(int argc, char** argv) {
    try {
        require(argc == 2, "Settings argument missing");
        setenv("DYNA_SLAM_MASK_SETTINGS", argv[1], 1);
        DynaSLAM::SegmentDynObject network;
        cv::Mat image(2, 3, CV_8UC1, cv::Scalar(0));
        cv::Mat mask = network.GetSegmentation(image);
        require(mask.type() == CV_8UC1 && mask.size() == image.size(), "Wrong mask format");
        require(cv::countNonZero(mask) == 1 && mask.at<unsigned char>(0, 0) == 1,
                "Detector mask was not normalized to 0/1");

        char pattern[] = "/tmp/dynaslam-mask-test-XXXXXX";
        char* root = mkdtemp(pattern);
        require(root != nullptr, "Cannot create test directory");
        const std::string nested = std::string(root) + "/nested/masks";
        network.GetSegmentation(image, nested, "frame.png");
        image.setTo(99);  // Would throw if inference runs instead of using cache.
        mask = network.GetSegmentation(image, nested, "frame.png");
        require(cv::countNonZero(mask) == 1, "Cached mask not reused");

        bool inferenceRejected = false;
        try { network.GetSegmentation(image); }
        catch (const std::exception& error) {
            inferenceRejected = std::string(error.what()).find("intentional detector failure") != std::string::npos;
        }
        require(inferenceRejected, "Python inference exception was ignored");
        image.setTo(88);
        bool shapeRejected = false;
        try { network.GetSegmentation(image); }
        catch (const std::exception&) { shapeRejected = true; }
        require(shapeRejected, "Invalid detector mask shape was ignored");
        cv::imwrite(nested + "/bad.png", cv::Mat::zeros(1, 1, CV_8UC1));
        bool cacheRejected = false;
        try { network.GetSegmentation(image, nested, "bad.png"); }
        catch (const std::exception&) { cacheRejected = true; }
        require(cacheRejected, "Invalid cached mask shape was ignored");
        unlink((nested + "/frame.png").c_str());
        unlink((nested + "/bad.png").c_str());
        rmdir(nested.c_str());
        rmdir((std::string(root) + "/nested").c_str());
        rmdir(root);
        std::cout << "Mask bridge/cache/error handling: PASS" << std::endl;
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
    return 0;
}
