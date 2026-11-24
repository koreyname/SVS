#ifndef SLAM_BATCH_TRACKING_LOG_H
#define SLAM_BATCH_TRACKING_LOG_H

#include "../ORBSLAM2/include/TrackingLog.h"
#include <cstdlib>
#include <iomanip>
#include <locale>
#include <sstream>

namespace BatchTracking
{
inline bool Enabled()
{
    static const bool enabled = [] {
        const char* value = std::getenv("SLAM_BATCH_TRACKING");
        return value && std::string(value) == "1";
    }();
    return enabled;
}

inline void Record(const std::string& line)
{
    if(Enabled())
        ORB_SLAM2::WriteTrackingRecord(line);
}

inline void Timestamp(const char* type, double timestamp, const std::string& suffix = "")
{
    if(!Enabled())
        return;
    std::ostringstream line;
    line.imbue(std::locale::classic());
    line << "[Tracking] " << type << " timestamp=" << std::setprecision(17) << timestamp << suffix;
    Record(line.str());
}
}

#endif
