#include "mlio_core/MLIOEstimator.h"

#include "factor_fusion/measurements/UnaryMeasurement1D.h"
#include "factor_fusion/measurements/UnaryMeasurement3D.h"
#include "factor_fusion/measurements/UnaryMeasurement6D.h"
#include "factor_fusion/interface/InterfacePrediction.h"
#include "factor_fusion/utils/color.h"

#include <iostream>
#include <stdexcept>
#include <numeric>
#include <cmath>
#include <algorithm>

namespace mlio {

// ---------------------------------------------------------------------------
// Constructor
// ---------------------------------------------------------------------------

MLIOEstimator::MLIOEstimator(const std::string& params_yaml,
                             const std::string& calib_yaml) {
    std::cout << YELLOW << "MLIOEstimator: " << GREEN
              << "++++++++ Setting Up ++++++++\n" << RESET;

    // 1. Load params (fills FactorConfig + KISSConfig)
    params_ = MLIOConfig::load(params_yaml);

    // 2. Load calibration (fills StaticTransforms from YAML instead of tf)
    staticTransformsPtr_ = CalibLoader::buildStaticTransforms(calib_yaml);
    factorConfigPtr_     = params_.factorConfig;

    // 2b. kiss.num_lidars (mlio_params.yaml) must match calibration.yaml's
    // lidar count. A mismatch used to fail silently: too few configured
    // lidars leaves Phase 1 bootstrap waiting forever for a frame_id that
    // will never map into the ID table; too many silently drops sensors.
    if (auto* calibTf = dynamic_cast<CalibStaticTransforms*>(staticTransformsPtr_.get())) {
        const int calibLidars  = calibTf->getNumberOfLidars();
        const int configLidars = params_.kissConfig->numberOfLidars;
        if (calibLidars != configLidars) {
            throw std::runtime_error(
                "MLIOEstimator: kiss.num_lidars (" + std::to_string(configLidars) +
                ") in mlio_params.yaml does not match the number of lidars "
                "declared in calibration.yaml (" + std::to_string(calibLidars) +
                "). These must match.");
        }
    }

    // 3. GNSS helpers
    gnssHandlerPtr_ = std::make_shared<GeographicLib::LocalCartesian>();
    useGnssPtr_     = std::make_shared<factor_fusion::UseGnss>();
    gnssUtilsPtr_   = std::make_shared<factor_fusion::GnssUtils>();

    // 4. KISS-ICP pipeline
    odometryPtr_ = std::make_shared<kiss_multi::pipeline::KissICP>(params_.kissConfig);

    // 5. PCL storage
    cloudKeyPoses6D_.reset(new pcl::PointCloud<PointTypePose>());

    // 6. Noise from params
    gnssHeadingNoise_ = params_.gnssHeadingNoise;
    gnssPitchNoise_   = params_.gnssPitchNoise;

    // 7. Initialise CoreInterface (creates GTSAM Core + background thread)
    if (!factor_fusion::CoreInterface::setup(factorConfigPtr_, staticTransformsPtr_))
        throw std::runtime_error("MLIOEstimator: CoreInterface::setup failed");

    std::cout << YELLOW << "MLIOEstimator: " << GREEN
              << "Set up successfully.\n" << RESET;
}

// ---------------------------------------------------------------------------
// feedImu
// ---------------------------------------------------------------------------

void MLIOEstimator::feedImu(double t,
                             const Eigen::Vector3d& acc,
                             const Eigen::Vector3d& gyro) {
    ++imuCallCounter_;

    // Permute axes to match the convention expected by the estimator
    // (z,x,y from the original EasyEstimator callback)
    Eigen::Vector3d linAcc (acc(0),  acc(1),  acc(2));
    Eigen::Vector3d angVel (gyro(0), gyro(1), gyro(2));

    // Track raw for bias monitoring
    axH_.append(linAcc(0)); ayH_.append(linAcc(1)); azH_.append(linAcc(2));
    wxH_.append(angVel(0)); wyH_.append(angVel(1)); wzH_.append(angVel(2));

    Eigen::Vector3d initPos = Eigen::Vector3d::Zero();
    double yaw_W_I = 0.0, speed = 0.0;

    if (!imuAnalyzed_) {
        imuAnalyzed_ = factor_fusion::CoreInterface::analyzeIMU(t, linAcc, angVel);
    } else if (!yawAndPositionInited() && imuAnalyzed_ && !factorConfigPtr_->usingGnssFlag) {
        factor_fusion::CoreInterface::initYawAndPosition(
            yaw_W_I, speed, imuFrame(), initPos, imuFrame());
    } else if (yawAndPositionInited() && imuAnalyzed_) {
        factor_fusion::CoreInterface::addImuMeasurementAndPublishState_(linAcc, angVel, t);
    }
}

// ---------------------------------------------------------------------------
// feedLidar
// ---------------------------------------------------------------------------

void MLIOEstimator::feedLidar(const LidarFrame& frame) {
    const std::string& frameID = frame.frame_id;
    const double timeKL        = frame.timestamp;
    const auto&  pts           = frame.points;

    // Phase 1: build lidar ID map from the first N frames after init
    if (!allLidarFramesDefined_ && yawAndPositionInited()) {
        if (frameToLidarIDMap_.find(frameID) == frameToLidarIDMap_.end()) {
            int lidarID = static_cast<int>(frameToLidarIDMap_.size());
            frameToLidarIDMap_[frameID] = lidarID;

            Eigen::Matrix4d T_I_L =
                staticTransformsPtr_->get_ST_frame1_frame2(imuFrame(), frameID);

            odometryKPtrMap_[frameID] = std::make_shared<factor_fusion::UnaryMeasurement6D>(
                "Lidar 6D", frameID, static_cast<int>(params_.lidarRate), timeKL,
                Eigen::Matrix4d::Identity(), params_.poseUnaryNoise);
            odometryKm1PtrMap_[frameID] = odometryKPtrMap_[frameID];

            T_O_R_ = factor_fusion::CoreInterface::getInitPose_();
            odometryPtr_->addToLocalMap(pts, T_O_R_ * T_I_L);

            if (onScan) {
                ScanOutput scan;
                scan.timestamp = timeKL;
                scan.frame_id = frameID;
                scan.T_odom_lidar = T_O_R_ * T_I_L;
                scan.T_odom_imu = T_O_R_;
                const Eigen::Matrix4d Tw = scan.T_odom_lidar;
                const Eigen::Matrix3d R = Tw.block<3, 3>(0, 0);
                const Eigen::Vector3d t = Tw.block<3, 1>(0, 3);
                // Subsample raw init cloud for viz (keep at most ~8k pts)
                const std::size_t stride = std::max<std::size_t>(1, pts.size() / 8000);
                scan.points_odom.reserve(pts.size() / stride + 1);
                for (std::size_t i = 0; i < pts.size(); i += stride)
                    scan.points_odom.emplace_back(R * pts[i] + t);
                onScan(scan);
            }

            if (onLocalMap) onLocalMap(odometryPtr_->getLocalMap());

            if (static_cast<int>(frameToLidarIDMap_.size()) ==
                params_.kissConfig->numberOfLidars) {
                allLidarFramesDefined_ = true;
                std::cout << YELLOW << "MLIOEstimator: " << BLUE
                          << "All lidar frames acquired — initial map built.\n" << RESET;
            }
        }
        return;
    }

    if (!yawAndPositionInited()) return;

    // Phase 2: normal operation
    auto it = frameToLidarIDMap_.find(frameID);
    if (it == frameToLidarIDMap_.end())
        throw std::runtime_error("MLIOEstimator::feedLidar: unknown frame_id '" + frameID + "'");

    const int lidarID = it->second;

    // Initial guess: most recent state closest to timeKL
    Eigen::Matrix4d T_O_R_init = T_O_R_;
    if (!stateQueue_.empty()) {
        const StateOutput* best = &stateQueue_.back();
        for (const auto& s : stateQueue_)
            if (s.timestamp <= timeKL) best = &s;
        T_O_R_init = best->T_odom_imu;
    }

    Eigen::Matrix4d T_I_L =
        staticTransformsPtr_->get_ST_frame1_frame2(imuFrame(), frameID);

    const auto& [frame_down, source, fitness, rms] = odometryPtr_->RegisterFrame(
        pts, T_O_R_init * T_I_L, lidarID);

    // Recover IMU-frame pose from the lidar-frame registration result
    const Eigen::Matrix4d pose = odometryPtr_->getLastLidarPose(lidarID);
    T_O_R_ = pose * staticTransformsPtr_->get_ST_frame1_frame2(frameID, imuFrame());

    // Quality-aware noise: inflate translation sigma when ICP fit is weak
    // (low inlier fitness / high residual), so a degenerate registration
    // (e.g. a side LiDAR staring down a featureless corridor wall) doesn't
    // enter the graph with the same confidence as a well-constrained one.
    auto scaleNoiseByQuality = [&](Eigen::Matrix<double, 6, 1> noise) {
        constexpr double kFitnessFloor = 0.15;
        const double clampedFitness = std::max(fitness, kFitnessFloor);
        double scale = std::min(1.0 / clampedFitness, 8.0);
        const double voxel = std::max(params_.kissConfig->voxel_size, 1e-3);
        scale *= 1.0 + std::min(rms / voxel, 4.0);
        noise(3) *= scale;  // tx
        noise(4) *= scale;  // ty
        noise(5) *= scale;  // tz
        return noise;
    };

    // Between-factor path: store the *raw LiDAR pose in odom* (`pose`).
    // addDualLidarOdometryMeasurement sandwiches IMU↔LiDAR extrinsics itself;
    // passing T_O_R_ here would double-apply them.
    odometryKPtrMap_[frameID] = std::make_shared<factor_fusion::UnaryMeasurement6D>(
        "Lidar 6D", frameID, static_cast<int>(params_.lidarRate), timeKL,
        pose, scaleNoiseByQuality(params_.poseBetweenNoise));

    if (lidarOdomCounter_ > 2) {
        // One absolute unary per sensor to pin the chain, then relative
        // between-factors for subsequent scans of that same sensor.
        if (!sentFirstUnaryMap_[frameID]) {
            auto firstMeas = std::make_shared<factor_fusion::UnaryMeasurement6D>(
                "Lidar 6D", frameID, static_cast<int>(params_.lidarRate), timeKL,
                T_O_R_, scaleNoiseByQuality(params_.poseUnaryNoise));
            factor_fusion::CoreInterface::addSingleLidarPoseMeasurement(*firstMeas);
            sentFirstUnaryMap_[frameID] = true;
        } else {
            factor_fusion::CoreInterface::addDualLidarOdometryMeasurement(
                *odometryKm1PtrMap_[frameID], *odometryKPtrMap_[frameID],
                scaleNoiseByQuality(params_.poseBetweenNoise), /*gpsOriented=*/false);
        }
    }

    // Get optimised pose
    T_O_I_opt_ = factor_fusion::CoreInterface::getOptimizedPose_();
    hasOptimizedPose_ = true;

    // Store key-pose
    double roll, pitch, yaw;
    conversion::matrix4dToRPY(T_O_I_opt_, roll, pitch, yaw);
    PointTypePose kp;
    kp.x = static_cast<float>(T_O_I_opt_(0, 3));
    kp.y = static_cast<float>(T_O_I_opt_(1, 3));
    kp.z = static_cast<float>(T_O_I_opt_(2, 3));
    kp.roll = static_cast<float>(roll);
    kp.pitch = static_cast<float>(pitch);
    kp.yaw  = static_cast<float>(yaw);
    kp.time = timeKL;
    kp.intensity = static_cast<float>(cloudKeyPoses6D_->size());
    cloudKeyPoses6D_->push_back(kp);

    // Update local map on real incremental motion since the *last map
    // update* — not on absolute distance from the origin. The old gate
    // (‖T_O_I_opt_‖ > 0.1) is true almost immediately after start and stays
    // true for the rest of the run, so it doesn't actually throttle map
    // updates at all once the vehicle has moved 10 cm from where it began.
    const double incrementalMotion =
        (T_lastMapUpdate_.inverse() * pose).block<3, 1>(0, 3).norm();
    if (incrementalMotion > params_.kissConfig->min_motion_th) {
        odometryPtr_->updateLocalMap(frame_down, pose);
        T_lastMapUpdate_ = pose;
    }

    // Debug viz: emit registered scan in the odom frame
    if (onScan) {
        ScanOutput scan;
        scan.timestamp = timeKL;
        scan.frame_id = frameID;
        scan.T_odom_lidar = pose;
        scan.T_odom_imu = T_O_R_;
        scan.points_odom.reserve(frame_down.size());
        const Eigen::Matrix3d R = pose.block<3, 3>(0, 0);
        const Eigen::Vector3d t = pose.block<3, 1>(0, 3);
        for (const auto& p : frame_down)
            scan.points_odom.emplace_back(R * p + t);
        onScan(scan);
    }

    if (onLocalMap) onLocalMap(odometryPtr_->getLocalMap());

    odometryKm1PtrMap_[frameID] = odometryKPtrMap_[frameID];
    ++lidarOdomCounter_;
}

// ---------------------------------------------------------------------------
// feedGnss
// ---------------------------------------------------------------------------

void MLIOEstimator::feedGnss(const GnssMeasurement& meas) {
    const double& sec_time = meas.timestamp;

    Eigen::Vector3d W_t_W_GnssF;
    gnssHandlerPtr_->Reset(factorConfigPtr_->referenceLatitude,
                           factorConfigPtr_->referenceLongitude,
                           factorConfigPtr_->referenceAltitude);
    gnssHandlerPtr_->Forward(meas.latitude, meas.longitude, meas.altitude,
                              W_t_W_GnssF(0), W_t_W_GnssF(1), W_t_W_GnssF(2));

    double gnssNF  = factorConfigPtr_->gnssNoiseFactor;
    Eigen::Vector3d covXYZ = meas.cov_xyz * gnssNF;

    double yaw_W_I = gnssUtilsPtr_->computeYaw(W_t_W_GnssF, W_t_W_GnssF_km1_);
    gnssYawH_.append(yaw_W_I);

    bool use_gps = useGnssPtr_->use_gnss(factorConfigPtr_, W_t_W_GnssF,
                                          W_t_W_GnssF_km1_, covXYZ,
                                          Eigen::Vector3d::Zero());

    double speed = 0.0;
    if (!yawAndPositionInited()) {
        factor_fusion::CoreInterface::initYawAndPosition(
            yaw_W_I, speed, imuFrame(), W_t_W_GnssF, gnssFrame());
    }

    if (yawAndPositionInited()) {
        factor_fusion::UnaryMeasurement3D meas_pos(
            "Gnss front", gnssFrame(),
            static_cast<int>(params_.gnssFrontRate), sec_time,
            W_t_W_GnssF, covXYZ);

        factor_fusion::CoreInterface::addsingleGnssPositionMeasurement(
            meas_pos, W_t_W_GnssF_km1_, covXYZ, use_gps);
    }

    W_t_W_GnssF_km1_ = W_t_W_GnssF;
}

// ---------------------------------------------------------------------------
// feedWheelSpeed
// ---------------------------------------------------------------------------

void MLIOEstimator::feedWheelSpeed(const WheelSpeed& meas) {
    ++kineCallCounter_;
    timeK_  = meas.timestamp;
    if (kineCallCounter_ == 1) timeKm1_ = timeK_;

    if (!yawAndPositionInited()) {
        timeKm1_ = timeK_;
        return;
    }

    if (meas.speed < 0.005) {
        ++staticCount_;
        moving_ = false;
    } else {
        staticCount_ = 0;
        moving_      = true;
    }

    if (!moving_ && staticCount_ > 20) {
        Eigen::Vector3d biasA(axH_.mean(), ayH_.mean(), azH_.mean());
        Eigen::Vector3d biasW(wxH_.mean(), wyH_.mean(), wzH_.mean());
        biasA(2) = 0.0;
        factor_fusion::CoreInterface::addZeroMotionMeasurement(timeKm1_, timeK_, biasA, biasW);
        std::cout << YELLOW << "MLIOEstimator :: Kine " << GREEN
                  << " Static factor added\n" << RESET;
    }

    timeKm1_ = timeK_;
}

// ---------------------------------------------------------------------------
// publishState_ — override (called from CoreInterface background thread)
// ---------------------------------------------------------------------------

void MLIOEstimator::publishState_(const double imuTimeK,
                                   const Eigen::Matrix4d& /*T_Ik_Ikm1*/,
                                   const Eigen::Matrix4d& T_O_Ik,
                                   const Eigen::Vector3d& Ic_v_W_Ic,
                                   const Eigen::Vector3d& I_w_W_I,
                                   const Eigen::MatrixXd& CovX,
                                   const Eigen::MatrixXd& CovV,
                                   const Eigen::Vector3d& AccBias,
                                   const Eigen::Vector3d& GyroBias) {
    // T_W_O_ is the map→odom transform; starts as identity until GNSS corrects it
    const Eigen::Matrix4d T_W_Ik = T_W_O_ * T_O_Ik;

    // Build output struct
    // T_O_Ik       : IMU-propagated / predicted pose from the IMU factor step
    // T_O_I_opt_   : latest GTSAM-optimized pose (refreshed here from the graph)
    T_O_I_opt_ = factor_fusion::CoreInterface::getOptimizedPose_();
    if (!hasOptimizedPose_ &&
        (T_O_I_opt_.block<3, 1>(0, 3).norm() > 1e-6 ||
         (T_O_I_opt_.block<3, 3>(0, 0) - Eigen::Matrix3d::Identity()).norm() > 1e-6)) {
        hasOptimizedPose_ = true;
    }

    StateOutput state;
    state.timestamp      = imuTimeK;
    state.T_odom_imu     = T_O_Ik;
    state.T_odom_imu_opt = T_O_I_opt_;
    state.T_map_imu      = T_W_Ik;
    state.has_optimized  = hasOptimizedPose_;
    state.velocity       = Ic_v_W_Ic;
    state.angular_vel    = I_w_W_I;
    state.acc_bias       = AccBias;
    state.gyro_bias      = GyroBias;

    // Covariance reorder: internal [rot,trans] → output [trans,rot]
    if (CovX.rows() == 6 && CovX.cols() == 6)
        state.cov_pose = conversion::reorderCovariancePoseToRos(CovX);
    if (CovV.rows() == 6 && CovV.cols() == 6)
        state.cov_vel  = CovV;

    // Keep rolling state queue (capped to imuBufferLength * 2 entries)
    stateQueue_.push_back(state);
    while (static_cast<int>(stateQueue_.size()) > factorConfigPtr_->imuBufferLength * 2)
        stateQueue_.pop_front();

    // Fire user callback
    if (onState) onState(state);

    // Console
    Eigen::Matrix3d rot = T_W_Ik.block<3, 3>(0, 0);
    std::cout << YELLOW << "State: " << RESET
              << "Pos: " << T_O_Ik(0,3) << " " << T_O_Ik(1,3) << " " << T_O_Ik(2,3)
              << "  RPY: " << rot.eulerAngles(0,1,2).transpose() << "\n";
}

} // namespace mlio
