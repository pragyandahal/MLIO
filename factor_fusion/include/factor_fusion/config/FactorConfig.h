#ifndef FACTORCONFIG_H
#define FACTORCONFIG_H

#include <Eigen/Eigen>

namespace factor_fusion {

struct FactorConfig {
  FactorConfig() {}

  // Strings
  std::string imuGravityDirection = "up";

  // Booleans
  /// ISAM
  bool useIsam = true;
  bool findUnusedFactorSlots = false;
  bool enableDetailedResults = false;
  bool enableRelinearization = true;
  bool evaluateNonlinearError = true;
  bool cacheLinearizedFactors = true;
  bool enablePartialRelinearizationCheck = true;

  /// Flags
  bool usingDynamicsGraphFlag = true;
  bool usingGnssFlag = true;
  bool usingLidarOdoFlag = true;
  bool usingKineFlag = true;
 
  // Whether to define the state at the Full IMU Frequency
  bool defineStateAtFullImuRate_ = true;

  // Integers
  int verboseLevel = 0;
  int imuBufferLength = 200;
  int additionalIterations = 0;
  int relinearizeSkip = 0;

  // Doubles
  double imuRate = 100;
  double maxSearchDeviation = 0.01;
  double imuTimeOffset = 0.0;
  double smootherLag = 6.0;
  double zeroMotionTh = 0.0;

  // GNSS Configuration
  double gnssOutlierThresold = 5;
  int gnssCounterThreshold = 10;
  double gnssCovarianceViolatedThreshold = 1;
  int gnssRequiredNumNotJumped = 5;
  int gnssCallbackUntilInit = 5;
  bool usingGnssReferenceFlag = false;
  double gnssNoiseFactor = 10;

  double referenceLatitude = 0;
  double referenceLongitude = 0;
  double referenceAltitude = 0;
  double referenceHeading = 0;

  /// IMU Noise Params
  double accNoiseDensityx = 0.025*0.025;
  double accNoiseDensityy = 0.025*0.025;
  double accNoiseDensityz = 0.05*0.05;
  double accBiasRandomWalk = 1e-8;

  double gyroNoiseDensityx = 1;
  double gyroNoiseDensityy = 0.002*0.002;
  double gyroNoiseDensityz = 0.002*0.002;
  double gyroBiasRandomWalk = 1e-8;

  double integrationNoiseDensity = 1.0;
  double biasAccOmegaPreint = 1.0;


  /// Optimization
  double positionReLinTh = 1e-3;
  double rotationReLinTh = 1e-3;
  double velocityReLinTh = 1e-3;
  double accBiasReLinTh = 1e-3;
  double gyroBiasReLinTh = 1e-3;
  double worstCaseOptimizationTime = 0.01;

  // Eigen
  Eigen::Vector3d accBiasPrior = Eigen::Vector3d(0.0, 0.0, 0.0);
  Eigen::Vector3d gyroBiasPrior = Eigen::Vector3d(-0.001, 0.0, 0.011);
};

}  // namespace factor_fusion

#endif  // FACTORCONFIG_H