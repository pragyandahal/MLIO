#ifndef FACTOR_FUSION_H
#define FACTOR_FUSION_H

// C++
#include <atomic>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <thread>

// Package
#include "factor_fusion/transforms/SensorStaticTransforms.h"
#include "factor_fusion/core/Core.hpp"
#include "factor_fusion/interface/InterfacePrediction.h"
#include "factor_fusion/config/FactorConfig.h"

#include "factor_fusion/measurements/BinaryMeasurement6D.h"
#include "factor_fusion/measurements/UnaryMeasurement1D.h"
#include "factor_fusion/measurements/UnaryMeasurement3D.h"
#include "factor_fusion/measurements/UnaryMeasurement6D.h"

namespace factor_fusion {
class CoreInterface {
    public:
        CoreInterface();                   // Constructor
        // Signal the background optimize thread to stop and join it before
        // destruction. A std::thread that is still joinable when its
        // destructor runs calls std::terminate() — this used to only be
        // reached in practice via an abrupt process kill (e.g. ROS SIGINT),
        // but a controlled Python object lifecycle (pybind11) hits it on
        // every normal exit, so it must be handled explicitly here.
        virtual ~CoreInterface();

    protected:
        virtual void publishState_(const double imuTimeK, const Eigen::Matrix4d& T_Ik_Ikm1, const Eigen::Matrix4d& T_O_Ik, const Eigen::Vector3d& Ic_v_W_Ic,
                     const Eigen::Vector3d& I_w_W_I,const Eigen::MatrixXd& CovX,const Eigen::MatrixXd& CovV,const Eigen::Vector3d& AccBias,const Eigen::Vector3d& GyroBias) = 0;
        void addImuMeasurementAndPublishState_(const Eigen::Vector3d& linearAcc, const Eigen::Vector3d& angularVel,
                                                          const double imuTimeK); 
        void publishStateAndMeasureTime_(const double imuTimeK, const Eigen::Matrix4d& T_Ik_Ikm1, const Eigen::Matrix4d& T_O_Ik,
                                                    const Eigen::Vector3d& I_v_W_I, const Eigen::Vector3d& I_w_W_I,const Eigen::MatrixXd& CovX,
                                                    const Eigen::MatrixXd& CovV,const Eigen::Vector3d& AccBias,const Eigen::Vector3d& GyroBias);
        // Factor graph
        std::shared_ptr<core::Core> corePtr_ = NULL;

        // Graph Config
        std::shared_ptr<FactorConfig> factorConfigPtr_ = NULL;
        std::shared_ptr<StaticTransforms> staticTransformsPtr_ = NULL;

        bool setup(std::shared_ptr<FactorConfig> graphConfigPtr, std::shared_ptr<StaticTransforms> staticTransformsPtr);
        // Required Initialization
        bool initYawAndPosition(const double yaw_W_frame1,const double velocity, const std::string& frame1, const Eigen::Vector3d& W_t_W_frame2,
                                const std::string& frame2);
        bool initYawAndPosition(const Eigen::Matrix4d& T_O_frame, const std::string& frameName);
        bool initYawAndPosition(Eigen::Matrix4d T_O_I);

        bool yawAndPositionInited();
        Eigen::Matrix4d getOptimizedPose_();
        Eigen::Matrix4d getInitPose_();

        bool analyzeIMU(const double& TimeK, const gtsam::Vector3& linearAcc, const gtsam::Vector3& angularVel);

        bool addImuMeasurement(const Eigen::Vector3d& linearAcc, const Eigen::Vector3d& angularVel, const double imuTimeK,
                                std::shared_ptr<InterfacePrediction>& predictionPtr);
        /// No return

        void addDualLidarOdometryMeasurement(const UnaryMeasurement6D& odometryKm1, const UnaryMeasurement6D& odometryK,
                                        const Eigen::Matrix<double, 6, 1>& poseBetweenNoise,bool gpsOriented);
        void addDualLidarOdometryMeasurement1(const UnaryMeasurement6D& odometryKm1, const UnaryMeasurement6D& odometryK,
                                        const Eigen::Matrix<double, 6, 1>& poseBetweenNoise,bool gpsOriented);
        
        void addDualGnssPositionMeasurement(const UnaryMeasurement3D& W_t_W_frameF, const Eigen::Vector3d& lastPositionF,
                                            const Eigen::Vector3d& estCovarianceXYZF,const UnaryMeasurement3D& W_t_W_frameR, const Eigen::Vector3d& lastPositionR,
                                            const Eigen::Vector3d& estCovarianceXYZR, const UnaryMeasurement1D& meas_yaw_W_I,const UnaryMeasurement1D& meas_pitch_W_I,
                                            int chosen_sensor);

        void addsingleGnssPositionMeasurement(const UnaryMeasurement3D& W_t_W_frame, const Eigen::Vector3d& lastPositionF,
                                            const Eigen::Vector3d& estCovarianceXYZF,const bool front);
        void addSingleLidarPoseMeasurement( const UnaryMeasurement6D& odometryK);
        
        void addGnssPositionMeasurement(const UnaryMeasurement3D& W_t_W_frame);
        void addGnssHeadingMeasurement(const UnaryMeasurement1D& yaw_W_frame);
        void addGnssPitchMeasurement(const UnaryMeasurement1D& yaw_W_frame);
        void addZeroMotionMeasurement(double timeKm1, double timeK,Eigen::Vector3d biasA,Eigen::Vector3d biasW);
        void addDynamicMeasurement(double timeK, Eigen::Vector2d velocities, Eigen::Vector2d Noises);


        
    private:
        // Methods -------------
        /// Worker functions
        //// Set Imu Attitude
        bool alignImu_();
        //// Initialize the graph
        void initGraph_(const double timeStamp_k);
        //// Updating the factor graph
        void optimizeGraph_();

        gtsam::Vector3 W_t_W_Frame1_to_W_t_W_Frame2_(const gtsam::Point3& W_t_W_frame1, const std::string& frame1, const std::string& frame2,
                                               const gtsam::Rot3& R_W_frame2);
       
        //// Get the robot heading from the two Gnss positions
        static gtsam::Point3 getVehicleHeading_(const Eigen::Vector3d& frontPosition, const Eigen::Vector3d& rearPosition);

        // Threads
        std::thread optimizeGraphThread_;  /// Thread 5: Update of the graph as soon as new lidar measurement has arrived
        std::atomic<bool> stopOptimizeGraphThread_{false};  /// Signals optimizeGraph_() to exit its loop so the thread can be joined

        // Mutex
        std::mutex initYawAndPositionMutex_;
        std::mutex optimizeGraphMutex_;

        /// Flags
        //// Configuration
        bool usingFallbackGraphFlag_ = false;

        //// Initialization
        bool alignedImuFlag_ = false;
        bool foundInitialYawAndPositionFlag_ = false;
        bool initedGraphFlag_ = false;
        bool receivedLidarOdometryFlag_ = false;

        //// During operation
        bool optimizeGraphFlag_ = false;
        bool gnssCovarianceViolatedFlagF_ = false;
        bool gnssCovarianceViolatedFlagR_ = false;
        bool normalOperationFlag_ = false;
        bool gnssUsed_ = false;
        bool lidarUnaryFactorInitialized_ = false;

        /// Times
        double imuTimeKm1_;
        double imuTimeOffset_ = 0.0;

        /// Transformations with timestamps
        /// Pose
        gtsam::Pose3 T_W_Ik_;
        gtsam::Pose3 T_O_Ik;
        gtsam::Pose3 T_W_Ikm1_;
        gtsam::Pose3 T_W_O_;

        gtsam::Matrix T_Ik_Ikm1;

        gtsam::Matrix T_Wl_Lj_ = Eigen::Matrix4d::Identity();
        gtsam::Matrix T_W_Ij_Graph_ = Eigen::Matrix4d::Identity();
        int lidarPseudoPointcounter_ = 0;

        bool relocalizationFlag = true;
        
        

        /// Velocity
        gtsam::Vector3 I_v_O_I_;
        gtsam::Vector3 I_w_O_I_;

        /// Timestamp
        double imuTimeK_;

        /// Other
       
        gtsam::Pose3 T_W_I_opt_;
        double optTime_;

        /// Attitudes
        double gravityConstant_ = 9.81;  // Will be overwritten

        // Initialization Stuff
        gtsam::Pose3 T_W_I0_;  // Initial IMU pose (in graph)
        double yaw_W_I0_;
        double velocity0;
        gtsam::Vector3 W_t_W_I0_;
        double imuAttitudePitch_;
        double imuAttitudeRoll_;

        Eigen::Vector3d gyro_bias;
        Eigen::Vector3d acc_bias;

        /// Counter
        long gnssCallbackCounter_ = 0;
        int gnssFailureCounter_  = 2;
        int gnssRNotJumpingCounter_ = 0;
        int gnssFNotJumpingCounter_ = 0;
        int staticCallCounter_ = 0;

        // Initial Imu Measuremnt Counter
        int imuMeasBeforeInit = 0;
};
} // namespace factor_fusion::core




#endif