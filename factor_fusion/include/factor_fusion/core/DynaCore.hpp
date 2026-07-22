#include <chrono>
#include <mutex>
#include <vector>
#include <stdexcept>
#include <string_view>
#include <thread>


// GTSAM
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearISAM.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/base/types.h>

#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

// Factors
#include <gtsam/base/Vector.h>


// Factors
#include "factor_fusion/factors/DynamicsFactor2.h"



namespace factor_fusion::dyna {

#define GREEN_START "\033[92m"
#define YELLOW_START "\033[33m"
#define RED_START "\033[31m"
#define COLOR_END "\033[0m"


class FactorDynamics {
public:
  FactorDynamics();
  
  // Destructor
  ~FactorDynamics(){};
private:

  std::mutex operateOnGraphDataDynaMutex_;
  std::mutex activelyUsingActiveGraphDynaMutex_;
  

  const auto newStateKey_() { return ++currentVariableKey_; }

  template <class CHILDPTR>
  bool addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr, const gtsam::NoiseModelFactor* noiseModelFactorPtr);
  template <class CHILDPTR>
  bool addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr, const gtsam::NoiseModelFactor* noiseModelFactorPtr,
                         const double measurementTimestamp);
  template <class CHILDPTR>
  bool addFactorSafelyToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr,
                               const gtsam::NoiseModelFactor* noiseModelFactorPtr, const double measurementTimestamp);
  inline void writeValueKeysToKeyTimeStampMap_(const gtsam::Values& values, const double measurementTime,
                                               std::shared_ptr<std::map<gtsam::Key, double>> keyTimestampMapPtr) {
    for (const auto& value : values) {
      (*keyTimestampMapPtr)[value.key] = measurementTime;
    }
  }

  static void addFactorsToSmootherAndOptimize(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> smootherPtr,
                                              const gtsam::NonlinearFactorGraph& newGraphFactors, const gtsam::Values& newGraphValues,
                                              const std::map<gtsam::Key, double>& newGraphKeysTimestampsMap);
  static gtsam::Vector2 calculateStateAtKey(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> graphPtr,const gtsam::Key& key);

  gtsam::ISAM2Params isamParams_;

  // Graphs
  std::shared_ptr<gtsam::IncrementalFixedLagSmoother> dynaSmootherPtr_;
  
  /// Data buffers
  std::shared_ptr<gtsam::NonlinearFactorGraph> dynaFactorsBufferPtr_;
  
  // Values map
  std::shared_ptr<gtsam::Values> dynaGraphValuesBufferPtr_;

  // Timestampmaps
  std::shared_ptr<std::map<gtsam::Key, double>> dynaGraphKeysTimestampsMapBufferPtr_;

  gtsam::Vector2 prevState_;
  gtsam::Vector2 predState_;
  gtsam::Vector2 dynaState_;

  /// Factor Graph
  gtsam::Key currentVariableKey_ = 0;  // Current state key
  double currentTime_;
  double pastTime_;

  // 
  int verboseLevel = 6;

  bool graph_initialized;

public:
    
    gtsam::Vector2 optimizeAndGetState();

    void addFactorsToDynaGraph(const double timeK,const Eigen::Vector3d imudata, const Eigen::Vector2d speedsteer, const double dt);

    bool initVelocityYawRateGraph(const double ts,double vx, double wz);

    const gtsam::Vector2& getDynaState() { return dynaState_; }
    const gtsam::Key getStateKey() { return ++currentVariableKey_; }
};
} // namespace factor_fusion::dyna