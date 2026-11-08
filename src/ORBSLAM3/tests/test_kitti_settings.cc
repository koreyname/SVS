#include "Settings.h"
#include "System.h"
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        ORB_SLAM3::Settings settings(argv[1], ORB_SLAM3::System::STEREO);
        if (settings.cameraType() != ORB_SLAM3::Settings::Rectified)
            throw std::runtime_error("Expected a rectified KITTI camera");
        if (!settings.camera1() || !std::isfinite(settings.bf()) || settings.bf() <= 0)
            throw std::runtime_error("Invalid stereo calibration");
        std::ostringstream description;
        description << settings;
        if (description.str().find("Stereo baseline:") == std::string::npos)
            throw std::runtime_error("Stereo settings were not printed completely");
        std::cout << "Rectified KITTI settings loaded and printed: PASS" << std::endl;
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
    return 0;
}
