#pragma once

#include <memory>
#include <string>
#include <vector>

#include "factor_fusion/transforms/SensorStaticTransforms.h"

namespace mlio {

// ---------------------------------------------------------------------------
// CalibStaticTransforms — concrete StaticTransforms loaded from YAML.
// Defined here so MLIOEstimator.h can dynamic_cast to it.
// ---------------------------------------------------------------------------
class CalibStaticTransforms : public factor_fusion::StaticTransforms {
public:
    void findTransformations() override {}   // no-op: set directly by CalibLoader

    const std::string& getOdomFrame() const { return odomFrame_; }
    const std::string& getMapFrame()  const { return mapFrame_;  }
    const std::string& getGnssFrame() const { return gnssFrame_; }
    const std::string& getLidarFrame(int idx) const { return lidarFrames_.at(idx); }
    int getNumberOfLidars() const { return static_cast<int>(lidarFrames_.size()); }

    std::string odomFrame_ = "odom";
    std::string mapFrame_  = "map";
    std::string gnssFrame_ = "gnss";
    std::vector<std::string> lidarFrames_;
};

// ---------------------------------------------------------------------------
// Calibration data parsed from calibration.yaml
// ---------------------------------------------------------------------------

struct LidarCalib {
    std::string frame;       // e.g. "lidar_front"
    Eigen::Matrix4d T_imu_lidar;  // transform: IMU ← Lidar
    Eigen::Matrix4d T_lidar_imu;  // inverse
};

struct GnssCalib {
    std::string frame;       // e.g. "gnss"
    Eigen::Matrix4d T_imu_gnss;
    Eigen::Matrix4d T_gnss_imu;
};

struct CalibData {
    std::string imu_frame;
    std::string odom_frame;
    std::string map_frame;
    std::vector<LidarCalib> lidars;
    GnssCalib gnss;
};

// ---------------------------------------------------------------------------
// CalibLoader
//
// Reads calibration.yaml and populates a StaticTransforms map.
// YAML format:
//
//   imu_frame: imu
//   odom_frame: odom
//   map_frame: map
//   lidars:
//     - frame: lidar_front
//       T_imu_lidar: [x, y, z, roll, pitch, yaw]   # metres / radians
//     - frame: lidar_rear
//       T_imu_lidar: [...]
//   gnss:
//     frame: gnss
//     T_imu_gnss: [x, y, z, roll, pitch, yaw]
// ---------------------------------------------------------------------------

class CalibLoader {
public:
    // Parse the file and return the raw calibration data.
    static CalibData load(const std::string& calib_yaml_path);

    // Parse the file and populate a StaticTransforms instance ready for use
    // by CoreInterface. Stores both T_A_B and T_B_A for every pair.
    static std::shared_ptr<factor_fusion::StaticTransforms>
    buildStaticTransforms(const std::string& calib_yaml_path);

private:
    // Convert a 6-element [x, y, z, roll, pitch, yaw] vector to a 4x4 matrix.
    static Eigen::Matrix4d vec6ToMatrix(const std::vector<double>& v);
};

} // namespace mlio
