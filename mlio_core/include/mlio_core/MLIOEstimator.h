#pragma once

#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

// Eigen
#include <Eigen/Dense>

// KISS-ICP
#include "kiss_multi/pipeline/KissICP.hpp"

// factor_fusion
#include "factor_fusion/interface/CoreInterface.hpp"
#include "factor_fusion/gnss/UseGnss.h"
#include "factor_fusion/gnss/GnssUtils.h"
#include "factor_fusion/measurements/UnaryMeasurement6D.h"

// GeographicLib
#include <GeographicLib/LocalCartesian.hpp>

// mlio_core
#include "mlio_core/DataTypes.h"
#include "mlio_core/CalibLoader.h"
#include "mlio_core/MLIOConfig.h"
#include "mlio_core/Conversions.h"

// PCL (for key-pose storage)
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

// PointXYZIRPYT — replaces the ROS-PCL macro version
struct PointXYZIRPYT {
    float x, y, z, intensity;
    float roll, pitch, yaw;
    double time;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
typedef PointXYZIRPYT PointTypePose;
typedef pcl::PointXYZI PointType;

namespace mlio {

// Simple moving-average / history buffer (replaces circular_buffer.h for
// scalar accumulation used in bias tracking).
template <typename T>
struct ScalarHistory {
    std::deque<T> q;
    std::size_t maxLen;
    explicit ScalarHistory(std::size_t n = 50) : maxLen(n) {}
    void append(T v) {
        q.push_back(v);
        if (q.size() > maxLen) q.pop_front();
    }
    T mean() const {
        if (q.empty()) return T{};
        T s = T{};
        for (auto& x : q) s += x;
        return s / static_cast<T>(q.size());
    }
    T std() const {
        if (q.size() < 2) return T{};
        T m = mean();
        T var = T{};
        for (auto& x : q) var += (x - m) * (x - m);
        return std::sqrt(var / static_cast<T>(q.size()));
    }
};

// ---------------------------------------------------------------------------
// MLIOEstimator
//
// Inherits factor_fusion::CoreInterface (GTSAM factor-graph back-end).
// All ROS dependencies removed:
//   - Input  : feedImu / feedLidar / feedGnss / feedWheelSpeed
//   - Output : onState / onLocalMap callbacks
// ---------------------------------------------------------------------------

class MLIOEstimator : public factor_fusion::CoreInterface {
public:
    // Construction --------------------------------------------------------
    MLIOEstimator(const std::string& params_yaml, const std::string& calib_yaml);

    // Input feed functions (called by Python layer or C++ driver) ---------
    void feedImu(double t, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro);
    void feedLidar(const LidarFrame& frame);
    void feedGnss(const GnssMeasurement& meas);
    void feedWheelSpeed(const WheelSpeed& meas);

    // Output callbacks (replace ROS publishers) ---------------------------
    // Set these before feeding data.
    std::function<void(const StateOutput&)>                   onState;
    std::function<void(const std::vector<Eigen::Vector3d>&)>  onLocalMap;
    // Fired after each successful LiDAR registration (scan in odom frame).
    std::function<void(const ScanOutput&)>                    onScan;

    // Accessors -----------------------------------------------------------
    const MLIOParams& params() const { return params_; }

private:
    // CoreInterface virtual override (called by background optimize thread)
    void publishState_(const double imuTimeK,
                       const Eigen::Matrix4d& T_Ik_Ikm1,
                       const Eigen::Matrix4d& T_O_Ik,
                       const Eigen::Vector3d& Ic_v_W_Ic,
                       const Eigen::Vector3d& I_w_W_I,
                       const Eigen::MatrixXd& CovX,
                       const Eigen::MatrixXd& CovV,
                       const Eigen::Vector3d& AccBias,
                       const Eigen::Vector3d& GyroBias) override;

    // Helpers
    CalibStaticTransforms* calib() {
        return dynamic_cast<CalibStaticTransforms*>(staticTransformsPtr_.get());
    }

    // Convenience wrappers that forward to CalibStaticTransforms
    const std::string& imuFrame()  { return calib()->getImuFrame();   }
    const std::string& odomFrame() { return calib()->getOdomFrame();  }
    const std::string& mapFrame()  { return calib()->getMapFrame();   }
    const std::string& gnssFrame() { return calib()->getGnssFrame();  }
    const std::string& lidarFrame(int i) { return calib()->getLidarFrame(i); }

    // ---------------------------------------------------------------------------
    // Member data
    // ---------------------------------------------------------------------------

    MLIOParams params_;

    // KISS-ICP pipeline
    std::shared_ptr<kiss_multi::pipeline::KissICP> odometryPtr_;

    // GNSS utilities
    std::shared_ptr<factor_fusion::UseGnss>              useGnssPtr_;
    std::shared_ptr<factor_fusion::GnssUtils>            gnssUtilsPtr_;
    std::shared_ptr<GeographicLib::LocalCartesian>       gnssHandlerPtr_;

    // Per-lidar odometry measurement maps (keyed by frame_id)
    std::map<std::string, std::shared_ptr<factor_fusion::UnaryMeasurement6D>> odometryKPtrMap_;
    std::map<std::string, std::shared_ptr<factor_fusion::UnaryMeasurement6D>> odometryKm1PtrMap_;
    std::map<std::string, int>  frameToLidarIDMap_;
    // Per-sensor: one absolute unary anchor, then relative between-factors.
    std::map<std::string, bool> sentFirstUnaryMap_;
    bool allLidarFramesDefined_ = false;

    // Pose of the local map at the last incremental map update (see
    // feedLidar's map-update gate).
    Eigen::Matrix4d T_lastMapUpdate_ = Eigen::Matrix4d::Identity();

    // State history used for initial-guess lookup (replaces odomQueue)
    std::deque<StateOutput> stateQueue_;

    // Scalar history for bias tracking
    ScalarHistory<double> axH_, ayH_, azH_;
    ScalarHistory<double> wxH_, wyH_, wzH_;
    ScalarHistory<double> gnssYawH_;

    // Pose bookkeeping
    Eigen::Matrix4d T_O_R_   = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d T_O_I_opt_= Eigen::Matrix4d::Identity();
    Eigen::Matrix4d T_W_O_   = Eigen::Matrix4d::Identity();
    bool hasOptimizedPose_   = false;

    // Per-lidar path storage (translation history for map publishing)
    std::map<std::string, std::vector<Eigen::Vector3d>> lidarPathMap_;

    // PCL key-pose cloud
    pcl::PointCloud<PointTypePose>::Ptr cloudKeyPoses6D_;

    // Flags / counters
    bool imuAnalyzed_     = false;
    bool gpsOriented_     = false;
    int  lidarOdomCounter_= 0;
    int  imuCallCounter_  = 0;
    int  kineCallCounter_ = 0;
    bool moving_          = false;
    int  staticCount_     = 0;

    // Kinematic
    double timeK_   = 0.0;
    double timeKm1_ = 0.0;

    // GNSS
    Eigen::Vector3d W_t_W_GnssF_km1_ = Eigen::Vector3d::Zero();

    // Noise (filled from params_)
    double gnssHeadingNoise_ = 0.1;
    double gnssPitchNoise_   = 0.2;
};

} // namespace mlio
