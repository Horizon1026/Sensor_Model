#include "radar.h"

#include "slam_operations.h"

#include "algorithm"
#include "cmath"
#include "cstdio"
#include "fstream"
#include "limits"
#include "utility"

namespace sensor_model {

bool Radar::ParseOneMeasureFromFile(const std::string &file_path, const double &time_stamp_offset_s, RadarMeasurement &measure) {
    std::ifstream file(file_path);
    std::string line;
    RETURN_FALSE_IF(!file.is_open() || !std::getline(file, line));

    measure.raw_points.clear();
    measure.doppler_velocities_mps.clear();
    measure.time_stamp_s = -std::numeric_limits<double>::max();
    while (std::getline(file, line)) {
        double time_stamp_ns = 0.0;
        double x = 0.0, y = 0.0, z = 0.0, doppler = 0.0;
        CONTINUE_IF(std::sscanf(line.c_str(), "%lf,%lf,%lf,%lf,%lf", &time_stamp_ns, &x, &y, &z, &doppler) != 5);
        const Vec3 point(x, y, z);
        const double time_stamp_s = time_stamp_ns * 1e-9 - time_stamp_offset_s;
        measure.time_stamp_s = std::max(measure.time_stamp_s, time_stamp_s);
        measure.raw_points.emplace_back(point);
        measure.doppler_velocities_mps.emplace_back(static_cast<float>(doppler));
    }
    return !measure.raw_points.empty();
}

}  // namespace sensor_model
