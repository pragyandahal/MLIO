
#ifndef FACTOR_FUSION_DATATYPES_HPP
#define FACTOR_FUSION_DATATYPES_HPP

#include<map>
#include"gtsam/base/Vector.h"

namespace factor_fusion {

// Map from time to 6D IMU measurements
typedef std::map<double, gtsam::Vector6, std::less<double>, Eigen::aligned_allocator<std::pair<const double, gtsam::Vector6>>> TimeToImuMap;

// Map from time to gtsam key
typedef std::map<double, gtsam::Key, std::less<double>, Eigen::aligned_allocator<std::pair<const double, gtsam::Key>>> TimeToKeyMap;

// Map from time to 5D Encoder Measurements
typedef std::map<double, gtsam::Vector5, std::less<double>, Eigen::aligned_allocator<std::pair<const double, gtsam::Vector5>>> TimeToEncoderMap;

}  // namespace factor_fusion

#endif  // FACTOR_FUSION_DATATYPES_HPP
