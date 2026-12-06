#ifndef _SENSOR_MODEL_RADAR_MODEL_H_
#define _SENSOR_MODEL_RADAR_MODEL_H_

#include "radar_measurement.h"

#include "basic_type.h"
#include "slam_basic_math.h"

namespace sensor_model {

/* Class Radar Model Declaration. */
class Radar {

public:
    Radar() = default;
    virtual ~Radar() = default;

    // CSV: timestamp[ns], x[m], y[m], z[m], doppler_velocity[mps]. Frame time is the latest retained point time.
    static bool ParseOneMeasureFromFile(const std::string &file_path, const double &time_stamp_offset_s, RadarMeasurement &measure);
};

}  // namespace sensor_model

#endif  // end of _SENSOR_MODEL_RADAR_MODEL_H_
