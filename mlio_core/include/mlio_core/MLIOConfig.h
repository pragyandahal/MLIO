#pragma once

#include <memory>
#include <string>

#include "factor_fusion/config/FactorConfig.h"
#include "kiss_multi/pipeline/KissICP.hpp"

namespace mlio {

// ---------------------------------------------------------------------------
// MLIOConfig
//
// Reads mlio_params.yaml and fills FactorConfig + KISSConfig.
// Replaces the ROS-param-server-based readParams.cpp.
//
// Expected YAML structure (all keys optional — defaults are shown):
//
//   sensors:
//     using_gnss:     false
//     using_lidar_odo: true
//     using_kine:     false
//
//   imu:
//     rate:               100
//     buffer_length:      200
//     gravity_direction:  up
//     time_offset:        0.0
//     acc_noise_x/y/z:    0.0004
//     acc_bias_random_walk: 1e-5
//     acc_bias_prior: [0.0, 0.0, 0.0]
//     gyr_noise_x/y/z:    0.0004
//     gyr_bias_random_walk: 1e-8
//     gyr_bias_prior: [0.0, 0.0, 0.0]
//     integration_noise:  1e-6
//     bias_acc_omega_preint: 1e-3
//
//   graph:
//     use_isam:             true
//     smoother_lag:         1.0
//     additional_iterations: 0
//     find_unused_slots:    false
//     enable_detailed:      true
//     enable_relinearization: true
//     evaluate_nonlinear_error: true
//     cache_linearized:     true
//     partial_relinearization: true
//     relinearize_skip:     1
//     position_relin_th:    5e-10
//     rotation_relin_th:    1e-10
//     velocity_relin_th:    1e-10
//     acc_bias_relin_th:    1e-10
//     gyr_bias_relin_th:    1e-10
//
//   lidar:
//     rate: 10
//     pose_between_noise:  [0.1,0.1,0.1,0.2,0.2,0.2]
//     pose_unary_noise:    [0.1,0.1,0.1,0.2,0.2,0.2]
//
//   kine:
//     kine_between_noise: [0.1,0.1,0.1,0.5,0.5,0.5]
//
//   gnss:
//     rate:               10
//     use_reference:      true
//     ref_lat:            0.0
//     ref_lon:            0.0
//     ref_alt:            0.0
//     ref_heading:        0.0
//     outlier_threshold:  0.65
//     covariance_threshold: 200.0
//     noise_factor:       50.0
//     heading_noise:      0.1
//     pitch_noise:        0.2
//
//   kiss:
//     num_lidars:         2
//     voxel_size:         1.0
//     max_range:          60.0
//     min_range:          0.0
//     max_points_per_voxel: 20
//     initial_threshold:  2.0
//     min_motion_th:      0.1
//     frame_rate:         10.0
// ---------------------------------------------------------------------------

struct MLIOParams {
    std::shared_ptr<factor_fusion::FactorConfig> factorConfig;
    std::shared_ptr<kiss_multi::pipeline::KISSConfig> kissConfig;

    // Sensor enable flags (for convenience in the estimator)
    bool usingGnss     = false;
    bool usingLidarOdo = true;
    bool usingKine     = false;

    // Per-sensor rates
    double lidarRate        = 10.0;
    double gnssFrontRate    = 10.0;
    double speedsteerRate   = 100.0;

    // Noise vectors
    Eigen::Matrix<double, 6, 1> poseBetweenNoise;
    Eigen::Matrix<double, 6, 1> poseUnaryNoise;
    Eigen::Matrix<double, 6, 1> kinematicBetweenNoise;

    double gnssHeadingNoise = 0.1;
    double gnssPitchNoise   = 0.2;
};

class MLIOConfig {
public:
    static MLIOParams load(const std::string& params_yaml_path);
};

} // namespace mlio
