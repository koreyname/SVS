#ifndef ORB_SLAM2_TRACKING_LOG_H
#define ORB_SLAM2_TRACKING_LOG_H

#include <fstream>
#include <iostream>
#include <mutex>
#include <string>

namespace ORB_SLAM2
{

inline void WriteTrackingFile(const std::string& record)
{
    static std::ofstream trace("tracking_states.log", std::ios::out);
    static std::mutex mutex;
    static bool warned = false;
    std::lock_guard<std::mutex> lock(mutex);
    trace << record << '\n' << std::flush;
    if(!trace && !warned)
    {
        std::cerr << "[Tracking] Cannot write tracking_states.log" << std::endl;
        warned = true;
    }
}

inline void WriteTrackingRecord(const std::string& record)
{
    WriteTrackingFile(record);
}

} // namespace ORB_SLAM2

#endif
