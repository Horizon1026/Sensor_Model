#ifndef _SENSOR_MODEL_LIDAR_MODEL_H_
#define _SENSOR_MODEL_LIDAR_MODEL_H_

#include "lidar_measurement.h"

#include "basic_type.h"
#include "slam_basic_math.h"

namespace sensor_model {

/* Class Lidar Model Declaration. */
class Lidar {

public:
    /* Options of Lidar Model. */
    struct Options {
        float kPositionNoiseSigma = 1.0f;
        float kRatioOfLowIntensityPointsToBeRemoved = 0.1f;
    };

public:
    Lidar() = default;
    virtual ~Lidar() = default;

    // CSV: timestamp[ns], x[m], y[m], z[m], intensity. Frame time is the latest retained point time.
    static bool ParseOneMeasureFromFile(const std::string &file_path, const double &time_stamp_offset_s, LidarMeasurement &measure);
    // Remove kRatioOfLowIntensityPointsToBeRemoved / num_of_all points with lower intensity.
    void RemoveLowIntensityPoints(LidarMeasurement &measure);
    // Move earliest point to front of vector, and newest point to back of vector.
    static void FixTimeStampIfNeeded(LidarMeasurement &measure);

    static bool ConvertPcdFileToPoints(const std::string &pcd_file, std::vector<Vec3> &points);
    static float ComputeRatioOfZeroIntensityPoints(const LidarMeasurement &measure);
    static void DownsampleLidarScan(const std::vector<Vec3> &all_raw_p_l, const uint32_t max_num_of_downsampled_points, std::vector<Vec3> &all_downsampled_p_l,
                                    const float radius = 40.0f, const float voxel_step = 1.0f);
    static void ElevationCompensation(const std::vector<Vec3> &all_raw_p_l, const float elevation_rad, std::vector<Vec3> &all_p_l);

    // Reference for member variables.
    Options &options() { return options_; }

    // Const reference for member variables.
    const Options &options() const { return options_; }

private:
    Options options_;
};

}  // namespace sensor_model

#endif  // end of _SENSOR_MODEL_LIDAR_MODEL_H_
