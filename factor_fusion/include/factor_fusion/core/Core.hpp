#ifndef CORE_HPP_
#define CORE_HPP_

// C++
#include <chrono>
#include <mutex>
#include <vector>

// GTSAM
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearISAM.h>
#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

// Factors
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

// Package
#include "factor_fusion/core/MainState.hpp"
#include "factor_fusion/config/FactorConfig.h"
#include "factor_fusion/factors/HeadingFactor.h"
#include "factor_fusion/factors/PitchFactor.h"
#include "factor_fusion/factors/DynamicVelocitiesFactor.h"
#include "factor_fusion/measurements/UnaryMeasurement6D.h"

#include "factor_fusion/utils/color.h"
#include "factor_fusion/imu/ImuAnalyzer.hpp"


# define OPTIMIZATION_TIME_THRESOLD 0.1          // SECOND


namespace factor_fusion::core {

class Core {
    public:
        Core(std::shared_ptr<FactorConfig> factorConfigPtr);                  // Constructor
        ~Core(){};                                                              // Destructor

        // Initialize the IMU analyzer

        using NavStateBias = std::tuple<gtsam::NavState, gtsam::imuBias::ConstantBias>;
        using CovTuple = std::tuple<gtsam::Matrix, gtsam::Matrix, gtsam::Matrix>;


        auto analyzeIMU(const double& TimeK, const gtsam::Vector3& linearAcc, const gtsam::Vector3& angularVel);
        bool initMainGraph(const double& TimeK, const double& velocity ,const gtsam::Pose3& init_pose);
        bool initImuPreIntegrator(const double g, const std::string& imuGravityDirection);

        // Adding the Factors to the Main Graph
        gtsam::NavState addImuFactorAndGetState (const double imuTimeK, bool& relocalizationFlag);
        gtsam::Key addLidarFactorToMainGraph(const double lidarTimeKm1, const double lidarTimeK, const double rate,
                                               const Eigen::Matrix<double, 6, 1>& poseBetweenNoise, const gtsam::Pose3& pose);
        void addPoseUnaryFactorToMainGraph(const double lidarTimeK, const double rate,
                                                   const Eigen::Matrix<double, 6, 1>& poseUnaryNoise, const gtsam::Pose3& unaryPose);
        
        void addGnssPositionUnaryFactorToMainGraph(double gnssTime, const double rate, const Eigen::Vector3d& gnssPositionUnaryNoise,
                                  const gtsam::Vector3& position);

        void addGnssHeadingFactorToMainGraph(double gnssTime, const double rate, const double gnssHeadingUnaryNoise, const double measuredYaw);
        void addGnssPitchFactorToMainGraph(double gnssTime, const double rate, const double gnssHeadingUnaryNoise, const double measuredYaw);
        bool addZeroMotionFactorToMainGraph(double timeKm1, double timeK,Eigen::Vector3d biasA, Eigen::Vector3d biasW);
        void addDynamicVelocitiesToMainGraph(double timeK, Eigen::Vector2d velocities,Eigen::Vector2d dynaVeloNoise);


        // Compute state at specific key
        gtsam::NavState optimizeAndGetState(double& currentTime);


        // IMU Buffer interface
        /// Estimate attitude from IMU
        inline bool estimateAttitudeFromImu(const std::string& imuGravityDirection, gtsam::Rot3& initAttitude, double& gravityMagnitude,
                                            Eigen::Vector3d& gyrBias, Eigen::Vector3d& accBias) {
            return imuBuffer_.estimateAttitudeFromImu(imuGravityDirection, initAttitude, gravityMagnitude, gyrBias, accBias);
        }
        /// Add to IMU buffer
        inline void addToIMUBuffer(double ts, const gtsam::Vector6& imuMeas) {
            imuBuffer_.addToIMUBuffer(ts, imuMeas);
        }

        // Getters
        const State& getGraphState() { return graphState_; }
        const gtsam::Key getStateKey() { return stateKey_; } 

    private:
        
        template <class CHILDPTR>
        bool addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr, const gtsam::NoiseModelFactor* noiseModelFactorPtr);
        template <class CHILDPTR>
        bool addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr, const gtsam::NoiseModelFactor* noiseModelFactorPtr,
                                const double measurementTimestamp);
        template <class CHILDPTR>
        bool addFactorSafelyToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr,
                               const gtsam::NoiseModelFactor* noiseModelFactorPtr, const double measurementTimestamp);

        void updateImuIntegrators_(const TimeToImuMap& imuMeas);

        CovTuple getCovarianceAtKey(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> graphPtr,const gtsam::Key& key);
        NavStateBias calculateStateAtKey(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> graphPtr, const gtsam::Key& key);

        // Add Factors for a smoother
        static void addFactorsToSmootherAndOptimize(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> smootherPtr,
                                              const gtsam::NonlinearFactorGraph& newGraphFactors, const gtsam::Values& newGraphValues,
                                              const std::map<gtsam::Key, double>& newGraphKeysTimestampsMap,
                                              const std::shared_ptr<FactorConfig> factorConfigPtr);

        const auto newStateKey_() { return ++stateKey_; }
        bool findGraphKeys_(double maxTimestampDistance, double timeKm1, double timeK, gtsam::Key& closestKeyKm1,
                                  gtsam::Key& closestKeyK, const std::string& name);

        imu::ImuBuffer imuBuffer_;

        std::shared_ptr<FactorConfig> factorConfigPtr_ = NULL;

        // Objects
        boost::shared_ptr<gtsam::PreintegratedCombinedMeasurements::Params> imuPreintegrationParamsPtr_;
        std::shared_ptr<gtsam::imuBias::ConstantBias> imuBiasPriorPtr_;
        State graphState_;
        gtsam::ISAM2Params isamParams_;

        // Graphs
        std::shared_ptr<gtsam::IncrementalFixedLagSmoother> mainSmootherPtr_;
        
        // Factor buffers
        std::shared_ptr<gtsam::NonlinearFactorGraph> mainFactorsBufferPtr_;
        
        // Values map
        std::shared_ptr<gtsam::Values> mainGraphValuesBufferPtr_;
        
        // Timestampmaps
        std::shared_ptr<std::map<gtsam::Key, double>> mainGraphKeysTimestampsMapBufferPtr_;


        gtsam::Key stateKey_ = 0;  // Current state key
        double stateTime_;
        double stateTimeKm1_;

        std::shared_ptr<gtsam::PreintegratedCombinedMeasurements>  predictionImuPreintegratorPtr_;
        std::shared_ptr<gtsam::PreintegratedCombinedMeasurements>  optimizationImuPreintegratorPtr_;

        inline void writeValueKeysToKeyTimeStampMap_(const gtsam::Values& values, const double measurementTime,
                                               std::shared_ptr<std::map<gtsam::Key, double>> keyTimestampMapPtr) 
        {
            for (const auto& value : values) {
            (*keyTimestampMapPtr)[value.key] = measurementTime;
            }
        }

        gtsam::Matrix imuPropagatedCovariance_;
        gtsam::NavState imuPropagatedState_;

        std::mutex operateOnGraphDataMutex_;
        std::mutex activelyUsingActiveGraphMutex_;


        // Need for Relocalization
        bool sentRelocalizationCommandAlready_ = false;
        bool relocalizationNeed_ = false;

};
}
#endif