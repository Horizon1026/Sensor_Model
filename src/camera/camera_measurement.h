#ifndef _SENSOR_MODEL_CAMERA_MEASUREMENT_H_
#define _SENSOR_MODEL_CAMERA_MEASUREMENT_H_

#include "basic_type.h"
#include "datatype_image.h"

namespace sensor_model {

/* Measurement of camera. */
struct CameraMeasurement {
    GrayImage image;
    double time_stamp_s = 0.0;
    // Params for rolling shutter camera.
    double rs_read_out_time_s = 0.0;
    int32_t rs_mid_row_index = 0;
};

}  // namespace sensor_model

#endif  // end of _SENSOR_MODEL_CAMERA_MEASUREMENT_H_
