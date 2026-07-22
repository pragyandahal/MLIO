#include "mlio_core/MLIOConfig.h"

#include <yaml-cpp/yaml.h>
#include <iostream>
#include <stdexcept>

namespace mlio {

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

namespace {

template <typename T>
T getOr(const YAML::Node& node, const std::string& key, T default_val) {
    if (node[key]) return node[key].as<T>();
    return default_val;
}

std::vector<double> getVec(const YAML::Node& node, const std::string& key,
                            std::vector<double> default_val) {
    if (node[key]) return node[key].as<std::vector<double>>();
    return default_val;
}

Eigen::Matrix<double, 6, 1> vec6(const std::vector<double>& v) {
    if (v.size() != 6)
        throw std::runtime_error("MLIOConfig: noise vector must have 6 elements");
    return (Eigen::Matrix<double, 6, 1>() << v[0], v[1], v[2], v[3], v[4], v[5]).finished();
}

} // anonymous namespace

// ---------------------------------------------------------------------------
// MLIOConfig::load()
// ---------------------------------------------------------------------------

MLIOParams MLIOConfig::load(const std::string& params_yaml_path) {
    YAML::Node root;
    try {
        root = YAML::LoadFile(params_yaml_path);
    } catch (const YAML::Exception& e) {
        throw std::runtime_error("MLIOConfig: cannot open '" + params_yaml_path + "': " + e.what());
    }

    MLIOParams p;
    p.factorConfig = std::make_shared<factor_fusion::FactorConfig>();
    p.kissConfig   = std::make_shared<kiss_multi::pipeline::KISSConfig>();

    auto& fc = *p.factorConfig;
    auto& kc = *p.kissConfig;

    // -----------------------------------------------------------------------
    // sensors
    // -----------------------------------------------------------------------
    const YAML::Node sensors = root["sensors"];
    if (sensors) {
        p.usingGnss     = getOr<bool>(sensors, "using_gnss",      false);
        p.usingLidarOdo = getOr<bool>(sensors, "using_lidar_odo", true);
        p.usingKine     = getOr<bool>(sensors, "using_kine",       false);
    }
    fc.usingGnssFlag     = p.usingGnss;
    fc.usingLidarOdoFlag = p.usingLidarOdo;
    fc.usingKineFlag     = p.usingKine;

    // -----------------------------------------------------------------------
    // imu
    // -----------------------------------------------------------------------
    const YAML::Node imu = root["imu"];
    if (imu) {
        fc.imuRate              = getOr<double>(imu, "rate",                    100.0);
        fc.imuBufferLength      = getOr<int>   (imu, "buffer_length",           200);
        fc.imuGravityDirection  = getOr<std::string>(imu, "gravity_direction", "up");
        fc.imuTimeOffset        = getOr<double>(imu, "time_offset",             0.0);

        fc.accNoiseDensityx     = getOr<double>(imu, "acc_noise_x", 4e-4);
        fc.accNoiseDensityy     = getOr<double>(imu, "acc_noise_y", 4e-4);
        fc.accNoiseDensityz     = getOr<double>(imu, "acc_noise_z", 4e-4);
        fc.accBiasRandomWalk    = getOr<double>(imu, "acc_bias_random_walk", 1e-5);

        fc.gyroNoiseDensityx    = getOr<double>(imu, "gyr_noise_x", 4e-4);
        fc.gyroNoiseDensityy    = getOr<double>(imu, "gyr_noise_y", 4e-4);
        fc.gyroNoiseDensityz    = getOr<double>(imu, "gyr_noise_z", 4e-4);
        fc.gyroBiasRandomWalk   = getOr<double>(imu, "gyr_bias_random_walk", 1e-8);

        fc.integrationNoiseDensity = getOr<double>(imu, "integration_noise",    1e-6);
        fc.biasAccOmegaPreint      = getOr<double>(imu, "bias_acc_omega_preint", 1e-3);

        auto accPrior = getVec(imu, "acc_bias_prior", {0.0, 0.0, 0.0});
        auto gyrPrior = getVec(imu, "gyr_bias_prior", {0.0, 0.0, 0.0});
        fc.accBiasPrior = Eigen::Vector3d(accPrior[0], accPrior[1], accPrior[2]);
        fc.gyroBiasPrior = Eigen::Vector3d(gyrPrior[0], gyrPrior[1], gyrPrior[2]);
    }

    // -----------------------------------------------------------------------
    // graph
    // -----------------------------------------------------------------------
    const YAML::Node graph = root["graph"];
    if (graph) {
        fc.useIsam                       = getOr<bool>  (graph, "use_isam",                   true);
        fc.smootherLag                   = getOr<double>(graph, "smoother_lag",                1.0);
        fc.maxSearchDeviation            = getOr<double>(graph, "max_search_deviation",        0.01);
        fc.additionalIterations          = getOr<int>   (graph, "additional_iterations",       0);
        fc.findUnusedFactorSlots         = getOr<bool>  (graph, "find_unused_slots",           false);
        fc.enableDetailedResults         = getOr<bool>  (graph, "enable_detailed",             true);
        fc.enableRelinearization         = getOr<bool>  (graph, "enable_relinearization",      true);
        fc.evaluateNonlinearError        = getOr<bool>  (graph, "evaluate_nonlinear_error",    true);
        fc.cacheLinearizedFactors        = getOr<bool>  (graph, "cache_linearized",            true);
        fc.enablePartialRelinearizationCheck = getOr<bool>(graph, "partial_relinearization",  true);
        fc.relinearizeSkip               = getOr<int>   (graph, "relinearize_skip",            1);
        fc.positionReLinTh               = getOr<double>(graph, "position_relin_th",           5e-10);
        fc.rotationReLinTh               = getOr<double>(graph, "rotation_relin_th",           1e-10);
        fc.velocityReLinTh               = getOr<double>(graph, "velocity_relin_th",           1e-10);
        fc.accBiasReLinTh                = getOr<double>(graph, "acc_bias_relin_th",           1e-10);
        fc.gyroBiasReLinTh               = getOr<double>(graph, "gyr_bias_relin_th",           1e-10);
    }

    // -----------------------------------------------------------------------
    // lidar
    // -----------------------------------------------------------------------
    const YAML::Node lidar = root["lidar"];
    if (lidar) {
        p.lidarRate = getOr<double>(lidar, "rate", 10.0);
        kc.frame_rate = p.lidarRate;

        p.poseBetweenNoise = vec6(getVec(lidar, "pose_between_noise",
            {0.1, 0.1, 0.1, 0.2, 0.2, 0.2}));
        p.poseUnaryNoise   = vec6(getVec(lidar, "pose_unary_noise",
            {0.1, 0.1, 0.1, 0.2, 0.2, 0.2}));
    } else {
        p.poseBetweenNoise << 0.1, 0.1, 0.1, 0.2, 0.2, 0.2;
        p.poseUnaryNoise   << 0.1, 0.1, 0.1, 0.2, 0.2, 0.2;
    }

    // -----------------------------------------------------------------------
    // kine
    // -----------------------------------------------------------------------
    const YAML::Node kine = root["kine"];
    if (kine) {
        p.kinematicBetweenNoise = vec6(getVec(kine, "kine_between_noise",
            {0.1, 0.1, 0.1, 0.5, 0.5, 0.5}));
    } else {
        p.kinematicBetweenNoise << 0.1, 0.1, 0.1, 0.5, 0.5, 0.5;
    }

    // -----------------------------------------------------------------------
    // gnss
    // -----------------------------------------------------------------------
    const YAML::Node gnss = root["gnss"];
    if (gnss) {
        p.gnssFrontRate                  = getOr<double>(gnss, "rate",               10.0);
        fc.usingGnssReferenceFlag        = getOr<bool>  (gnss, "use_reference",      true);
        fc.referenceLatitude             = getOr<double>(gnss, "ref_lat",            0.0);
        fc.referenceLongitude            = getOr<double>(gnss, "ref_lon",            0.0);
        fc.referenceAltitude             = getOr<double>(gnss, "ref_alt",            0.0);
        fc.referenceHeading              = getOr<double>(gnss, "ref_heading",        0.0);
        fc.gnssOutlierThresold           = getOr<double>(gnss, "outlier_threshold",  0.65);
        fc.gnssCovarianceViolatedThreshold = getOr<double>(gnss, "covariance_threshold", 200.0);
        fc.gnssNoiseFactor               = getOr<double>(gnss, "noise_factor",       50.0);
        p.gnssHeadingNoise               = getOr<double>(gnss, "heading_noise",      0.1);
        p.gnssPitchNoise                 = getOr<double>(gnss, "pitch_noise",        0.2);
    }

    // -----------------------------------------------------------------------
    // kiss
    // -----------------------------------------------------------------------
    const YAML::Node kiss = root["kiss"];
    if (kiss) {
        kc.numberOfLidars       = getOr<int>   (kiss, "num_lidars",          2);
        kc.voxel_size           = getOr<double>(kiss, "voxel_size",          1.0);
        kc.max_range            = getOr<double>(kiss, "max_range",           60.0);
        kc.min_range            = getOr<double>(kiss, "min_range",           0.0);
        kc.max_points_per_voxel = getOr<int>   (kiss, "max_points_per_voxel", 20);
        kc.initial_threshold    = getOr<double>(kiss, "initial_threshold",   2.0);
        kc.min_motion_th        = getOr<double>(kiss, "min_motion_th",       0.1);
        if (!root["lidar"]) {
            kc.frame_rate       = getOr<double>(kiss, "frame_rate",          10.0);
            p.lidarRate         = kc.frame_rate;
        }
    }

    std::cout << "[MLIOConfig] Loaded params from: " << params_yaml_path << "\n"
              << "  gnss=" << p.usingGnss << " lidar=" << p.usingLidarOdo
              << " kine=" << p.usingKine
              << " numLidars=" << kc.numberOfLidars << "\n";

    return p;
}

} // namespace mlio
