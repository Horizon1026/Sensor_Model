#ifndef _SENSOR_MODEL_RADAR_MEASUREMENT_H_
#define _SENSOR_MODEL_RADAR_MEASUREMENT_H_

#include "basic_type.h"

namespace sensor_model {

/* Measurement of Radar. */
struct RadarMeasurement {
    double time_stamp_s = 0.0;
    int32_t direction_id = 0;
    std::vector<Vec3> raw_points;
    std::vector<float> doppler_velocities_mps;
};

}  // namespace sensor_model

#endif  // end of _SENSOR_MODEL_RADAR_MEASUREMENT_H_
